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
from desktop.core.visual_calibration import (
    FINGERS, PALM_TAG, TIP_TAG, VisualRecording, solve_visual, tag_predictions,
)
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
    corners, ids = visual_camera._detect(left, detector)
    right_tags = visual_camera._detect(right, detector)
    selected = {17, 42}
    assert set(ids) == selected
    hits = visual_camera._unique_corners(corners, ids)
    other = visual_camera._unique_corners(*right_tags)
    pairs = {tag: (hits[tag], other[tag]) for tag in selected}
    jpeg = visual_camera._stereo_preview(left, right, (corners, ids), right_tags, pairs, {})
    preview = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    width = visual_camera.PREVIEW_WIDTH
    height = round(left.shape[0] * width / left.shape[1])
    assert preview.shape[:2] == (height, 2 * width)
    # The rig projects each tag at different pixels in the two eyes.
    for eye, tags in zip(np.hsplit(preview, 2), (hits, other)):
        for points in tags.values():
            for x, y in np.rint(points[0] * (width / left.shape[1], height / left.shape[0])).astype(int):
                b, g, r = eye[y, x]
                assert b < 70 and min(g, r) > 180
    poses = visual_camera._stereo_poses(pairs, rig)
    assert set(poses) == selected
    # Preview can track a single tag, but still requires both eyes.
    assert set(visual_camera._stereo_poses({42: pairs[42]}, rig)) == {42}
    np.testing.assert_allclose(poses[17][:3, 3], [0, 0, .43], atol=.004)
    assert set(visual_camera._unique_corners((*corners, corners[0]), (*ids, ids[0]))) == selected - {ids[0]}


@pytest.mark.parametrize('background', [0, 255])
def test_preview_marks_refined_corners_and_moves_labels_at_edges(monkeypatch, background):
    corners = np.float32([[[320.6, 140.3], [528.2, 146.7], [512.5, 340.8], [320.4, 328.2]]])
    text = {}
    put = cv2.putText
    def trace(image, label, origin, font, scale, color, *args):
        text[label] = origin, color
        return put(image, label, origin, font, scale, color, *args)
    monkeypatch.setattr(cv2, 'putText', trace)
    left = np.full((480, 848), background, np.uint8)
    edge = corners + np.float32((305, 0))
    tags = ([corners, edge], (42, 7))
    jpeg = visual_camera._stereo_preview(left, left, tags, tags, {42, 7}, {42: (.124, 1.789)})
    image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    b, g, r = cv2.split(image[125:165, 220:292])
    assert np.count_nonzero((g > 150) & (b < 100) & (r < 100)) > 20
    assert np.count_nonzero((g < 60) & (b < 60) & (r < 60)) > 50
    for x, y in np.rint(corners[0] * (512 / 848, 290 / 480)).astype(int):
        b, g, r = image[y, x]
        assert b < 70 and min(g, r) > 180
    assert text['T 0.12'][1] == (255, 255, 0) and text['R 1.79'][1] == (0, 160, 255)
    # The gap between the tags is too narrow for the first label. Keep it off both tags.
    x = text['T 0.12'][0][0]
    assert x == text['R 1.79'][0][0] and 0 < x < 193
    assert text['T --'][0][0] == text['R --'][0][0] < 377


def test_jitter_rms_wraparound_and_independent_loss():
    a, b = np.eye(4), np.eye(4)
    b[:3, 3] = [.006, .008, 0.]
    for pose, angle in [(a, 179.), (b, -179.)]:
        pose[:3, :3] = cv2.Rodrigues(np.array([0., 0., np.deg2rad(angle)]))[0]
    assert visual_camera._pose_rms([a, b]) == pytest.approx((5., 1.))
    one, two = visual_camera._Jitter(), visual_camera._Jitter()
    for i in range(4):
        for history in (one, two):
            assert history.add(i / 4, b if i == 0 else a) is None
    assert one.add(1., a) == pytest.approx(visual_camera._pose_rms([b, a, a, a, a]))
    assert one.add(1.25, a) == pytest.approx((0., 0.), abs=2e-6)
    assert two.add(1.25, a) is None  # Exactly .5 s since its last pose.


@pytest.mark.parametrize('bit_errors', [0, 1, 2])
def test_palm_tag_corrects_at_most_one_bit(bit_errors):
    left, right, rig, detector = _images(tag=0, bit_errors=bit_errors)
    corners, ids = visual_camera._detect(left, detector)
    expected = {0, 42} if bit_errors < 2 else {42}
    assert set(ids) == expected
    hits = visual_camera._unique_corners(corners, ids)
    other = visual_camera._unique_corners(*visual_camera._detect(right, detector))
    poses = visual_camera._stereo_poses({tag: (hits[tag], other[tag]) for tag in hits}, rig)
    assert set(poses) == expected
    if 0 in poses:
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
    assert _pair_time(None, left, key, now) is None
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


def test_stereo_preview_shows_unpaired_tags_and_never_reuses_a_missing_eye(monkeypatch):
    left, right, rig, detector = _images()
    blank = np.full_like(left, 255)
    inputs, consumed = Queue(), Queue()

    def frames(stop):
        while not stop.is_set():
            try:
                a, b, stamp = inputs.get(timeout=.05)
            except Empty:
                continue
            yield a, b, rig, stamp
            consumed.put(True)

    monkeypatch.setattr(visual_camera, '_real_frames', frames)
    camera = visual_camera.VisualCamera()

    def preview(a, b, stamp):
        inputs.put((a, b, stamp))
        assert consumed.get(timeout=2)
        _, jpeg = camera.preview_frame('stereo')
        return np.hsplit(cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR), 2)

    def check_outlines(image, source, paired):
        # Sample the actual top edge, not the orange R text or yellow corners.
        tags = visual_camera._unique_corners(*visual_camera._detect(source, detector))
        assert len(tags) == 2
        scale = np.array(image.shape[1::-1]) / source.shape[::-1]
        for tag, corners in tags.items():
            x, y = np.rint(corners[0, :2].mean(axis=0) * scale).astype(int)
            color = (255, 255, 0) if tag in paired else (0, 128, 255)
            np.testing.assert_allclose(image[y, x], color, atol=40)

    try:
        assert camera.start('stereo')
        a, b = preview(left, right, 1.)
        check_outlines(a, left, {17, 42})
        check_outlines(b, right, {17, 42})
        assert camera.begin_recording('stereo', 17, [42]) is not None
        _, other, _, _ = _images(tag=9)
        a, b = preview(left, other, 1.5)
        check_outlines(a, left, {42})
        check_outlines(b, other, {42})
        a, b = preview(blank, right, 2.)
        assert a.mean() > 250
        check_outlines(b, right, set())  # right still detected without a left hit
        a, b = preview(left, right, None)
        check_outlines(a, left, set())  # both visible, timestamps not usable
        check_outlines(b, right, set())
        assert not camera.snapshot('stereo')[1]
        a, b = preview(left, None, None)
        check_outlines(a, left, set())
        assert b.mean() < 5
        a, b = preview(None, right, None)
        assert a.mean() < 5
        check_outlines(b, right, set())
        camera.end_recording('stereo')
        assert camera.frames('stereo', 0) == ()
        a, b = preview(left, right, 3.)
        check_outlines(a, left, {17, 42})
        check_outlines(b, right, {17, 42})
        assert camera.snapshot('stereo')[1]
    finally:
        camera.close()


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

    def fit(pairs, _rig):
        if not fits:
            entered.set()
            assert release.wait(3)
        fits.append(pairs)
        return dict.fromkeys(pairs, np.eye(4))

    def detect(image, _detector):
        n = image if isinstance(image, int) else int(image[0, 0])
        return (n, n, n), (17, 42, 99)

    monkeypatch.setattr(visual_camera, '_real_frames', frames)
    monkeypatch.setattr(visual_camera, '_detect', detect)
    monkeypatch.setattr(visual_camera, '_stereo_preview', lambda n, right, *_: bytes([n, right[0, 0]]))
    monkeypatch.setattr(visual_camera, '_stereo_poses', fit)
    camera = visual_camera.VisualCamera()
    owner = 'preview-owner'

    def send(n):
        inputs.put(n)
        assert consumed.get(timeout=2) == n
        assert camera.preview_frame(owner) == (n, bytes([n, n]))

    try:
        assert camera.start(owner)
        send(1)
        assert entered.wait(2)
        if restart != 'preview':
            assert camera.begin_recording(owner, 17, [42]) == 1
        send(2)
        send(3)
        send(4)
        assert not fits and not camera.frames(owner, 0)
        if restart:
            if restart != 'preview':
                camera.end_recording(owner)
            assert camera.begin_recording(owner, 17, [99]) == 4
            send(5)
        release.set()
        expected = [5] if restart else [4]
        until = time.monotonic() + 2
        while len(camera.frames(owner, 0)) < len(expected) and time.monotonic() < until:
            time.sleep(.005)
        rows = camera.frames(owner, 0)
        assert [(f.sequence, f.stamp) for f in rows] == [(n, float(n)) for n in expected]
        assert fits == [dict.fromkeys((17, 42, 99), (n, n)) for n in (1, *expected)]
        assert set(rows[0].poses) == {17, 99 if restart else 42}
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


def test_flush_tag_centers_and_detector_axes_match_calibration_urdf():
    # URDF_FOR_CALIBRATION_1: center on the rim plane, not the recessed floor.
    np.testing.assert_allclose(PALM_TAG[:3, 3] * 1000, [5.526, -59.043, 53.775], atol=.01)
    np.testing.assert_allclose(TIP_TAG[:3, 3] * 1000, [-.022, 64.945, 9.402], atol=.01)
    np.testing.assert_allclose(PALM_TAG[:3, :3], [[-1, 0, 0], [0, 0, -1], [0, -1, 0]], atol=1e-6)
    c, s = np.cos(np.deg2rad(12)), np.sin(np.deg2rad(12))
    np.testing.assert_allclose(TIP_TAG[:3, :3], [[-1, 0, 0], [0, -c, -s], [0, -s, c]], atol=1e-6)
    np.testing.assert_allclose(np.abs(CORNERS[:, :2]), .025)


@pytest.mark.parametrize('finger, tip_number, zero_mm', [
    ('Thumb', 1, [85.078, 34.775, 154.698]),
    ('Index', 2, [45.871, -186.088, -6.333]),
    ('Middle', 3, [21.571, -186.088, -6.333]),
    ('Ring', 4, [-2.129, -186.088, -6.333]),
    ('Little', 5, [-27.267, -172.707, -6.333]),
])
def test_tag_predictions_recover_straight_and_bent_links(finger, tip_number, zero_mm):
    model = Kinematics(DEFAULT_URDF_PATH)
    geometry = contact._geometry_from_mappings(contact.initial_mappings())
    angles = np.array([[0.] * 21, [5., 25., 45., 20.] * 5 + [30.]])
    counts = (angles - geometry[:, 6]) / geometry[:, 5]
    observed = tag_predictions(model, geometry, counts, FINGERS.index(finger))
    # Independent FK reference: desktop joint zeros with the six CAD fixed mounts.
    np.testing.assert_allclose(observed[0, :3, 3] * 1000, zero_mm, atol=.01)
    links = model.link_transforms(angles, link_names=('link_left_palm_1', f'link_finger_tip_{tip_number}'))
    recovered = PALM_TAG @ observed @ np.linalg.inv(TIP_TAG)
    np.testing.assert_allclose(recovered, np.linalg.solve(links[:, 0], links[:, 1]), atol=1e-12)


def test_visual_fit_is_projected_and_uses_the_full_trajectory():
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
    poses = tag_predictions(model, truth, counts, 3)
    result = solve_visual({3: list(zip(counts[:, joints], poses)), 4: []}, mappings)
    assert result['joints'] == joints
    # The synthetic 7.28 mm translation lies outside the 5 mm ball.
    assert result['k'][joints[0]] / base[joints[0], 5] == pytest.approx(1.2, abs=.015)
    assert result['k'][0] == result['base_k'][0] and model.names[0] not in result['origins']
    metrics = result['metrics'][3]
    params = np.asarray(result['params'])
    assert np.linalg.norm(params[:, :3], axis=1).max() <= .005000001
    assert np.rad2deg(np.linalg.norm(params[:, 3:5], axis=1)).max() <= 8.000001
    assert metrics['samples'] == 40 and metrics['rejected'] == 0
    assert metrics['after'] == metrics['train']
    assert 'time' not in metrics['curves']  # legacy samples use sample numbers
    assert metrics['curves']['angles'][0][0] == 1
    assert metrics['after'][0] < metrics['before'][0] * .05
    assert metrics['after'][1] < metrics['before'][1] * .05


def test_visual_rms_bins_exclude_rejected_frames_and_preserve_angle_timeline(monkeypatch):
    mappings = contact.initial_mappings()
    fitted = contact._geometry_from_mappings(mappings)
    fitted[20, 5:] = 1., -1.
    sizes = []

    def fit(initial, joints, n, residual):
        sizes.append(n)
        return fitted, None

    monkeypatch.setattr(contact, 'fit_joints', fit)
    counts = np.zeros((5, 21))
    counts[:, 20] = [0, 0, 0, 3, 0]
    poses = tag_predictions(Kinematics(DEFAULT_URDF_PATH), fitted, counts, 4)
    poses[:, 0, 3] += np.array([3, 23, 4, 0, 5]) / 1000
    poses[-1, :3, :3] = poses[-1, :3, :3] @ cv2.Rodrigues(np.deg2rad([0., 0., 6.]))[0]
    rows = list(zip(counts[:, 16:], poses, [10., 10.05, 10.1, 10.5, 11.5]))
    m = solve_visual({4: rows}, mappings)['metrics'][4]
    assert sizes == [4] and m['rejected'] == 1
    assert m['train'] == pytest.approx([np.sqrt(50/4), 3.])
    t = m['curves']['time']
    assert t[0] == pytest.approx([.25, np.sqrt(25/2), 0., 2])
    assert t[1] == pytest.approx([.75, 0., 0., 1])
    assert t[2] == [1.25, None, None, 0]
    assert t[3] == pytest.approx([1.75, 5., 6., 1])
    angles = np.array(m['curves']['angles'])
    np.testing.assert_allclose(angles[:, 0], [0., .05, .1, .5, 1.5])
    np.testing.assert_allclose(angles[:, 5], [-1., -1., -1., 2., -1.])  # CMC, not change from start


def test_visual_refits_once_from_original_parameters_when_either_limit_is_exceeded(monkeypatch):
    mappings = contact.initial_mappings()
    base = contact._geometry_from_mappings(mappings)
    first = base.copy()
    first[16, 6] += 1
    counts = np.zeros((8, 21))
    counts[:, 16] = np.arange(8) * 100  # moving throughout
    poses = tag_predictions(Kinematics(DEFAULT_URDF_PATH), first, counts, 4)
    # Keep exact limits; reject position only, rotation only, and both.
    poses[:, 0, 3] += np.array([11, 10, 0, 10, 9, 10.1, 0, 0]) / 1000
    for pose, deg in zip(poses, [7, 0, 6, 6, 5, 0, 6.1, 0]):
        pose[:3, :3] = pose[:3, :3] @ cv2.Rodrigues(np.deg2rad([0., 0., deg]))[0]
    rows = list(zip(counts[:, 16:], poses, [0., .5, .6, .7, .8, 1., 1.1, 1.5]))
    sizes = []

    def fit(initial, joints, n, residual):
        np.testing.assert_array_equal(initial, base)
        sizes.append(n)
        assert len(residual(initial)) == 6*n
        return (first if len(sizes) == 1 else base), None

    monkeypatch.setattr(contact, 'fit_joints', fit)
    m = solve_visual({4: rows}, mappings, holdout_fraction=0)['metrics'][4]
    assert sizes == [8, 5] and m['rejected'] == 3
    assert m['before'] == pytest.approx(m['train'])  # same final rows, same parameters
    bins = m['curves']['time']
    assert [(b[0], b[3]) for b in bins] == [(.75, 4), (1.25, 0), (1.75, 1)]
    assert bins[1][1:3] == [None, None]
    sizes.clear()
    with pytest.raises(ValueError, match='No clean Thumb'):
        solve_visual({4: rows[5:7]}, mappings)
    assert sizes == [2]
    with pytest.raises(ValueError, match='holdout_fraction'):
        solve_visual({4: rows}, mappings, holdout_fraction=.2)


def test_visual_cleaning_rejects_shared_frame_and_single_jump_through_end_of_take():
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
    for i, _, _, target, train, n in _training_rows(samples, base, 0):
        assert n == 20 and target[18, 0, 3] == .025
        assert set(range(n)) - set(train) == ({7, 12, 18} if i == 0 else {7, 18})


def test_visual_zero_packet_is_rejected_before_interpolation():
    take = VisualRecording(17, {3: 42, 4: 32}, ((1000,) * 21, (5000,) * 21), 99.)
    bad = _encoder(0, 1150, 100.)
    from dataclasses import replace
    bad = replace(bad, values=(1150,)*12 + (0,)*4 + (1150,)*5)
    take.observe([bad, _encoder(20, 1200, 100.02)],
                 [VisualFrame(1, 100.01, dict.fromkeys((17, 42, 32), np.eye(4)))])
    assert not take.samples[3] and len(take.samples[4]) == 1
