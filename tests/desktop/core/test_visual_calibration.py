import threading
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from desktop.paths import DEFAULT_URDF_PATH
from desktop.core import contact_calibration as contact, visual_camera
from desktop.core.communication.feedback_history import FeedbackFrame
from desktop.core.kinematics import Kinematics
from desktop.core.visual_calibration import VisualRecording, solve_visual, tag_predictions
from desktop.core.visual_camera import CORNERS, VisualFrame, _pair_time, stereo_pose, track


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


def _images():
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    marker = cv2.aruco.generateImageMarker(dictionary, 17, 128)
    source = np.float32([[0, 0], [127, 0], [127, 127], [0, 127]])
    rig = _rig()
    T = np.eye(4)
    T[:3, :3] = np.diag([1., -1., -1.])
    T[2, 3] = .43
    frames = []
    for camera, pose in ((rig[0], T), (rig[1], rig[2] @ T)):
        H = cv2.getPerspectiveTransform(source, _project(camera, pose).astype(np.float32))
        frames.append(cv2.warpPerspective(marker, H, visual_camera.SIZE, borderValue=255))
    return *frames, rig, cv2.aruco.ArucoDetector(dictionary)


def test_preview_marks_nonzero_ids_without_using_single_eye_for_pose():
    left, right, rig, detector = _images()
    image, ids, poses = track(left, right, rig, detector)
    assert ids == [17] and set(poses) == {17}
    np.testing.assert_allclose(poses[17][:3, 3], [0, 0, .43], atol=.004)
    assert np.any(image[:, :, 0] != image[:, :, 1])
    image, ids, poses = track(left, None, rig, detector)
    assert ids == [17] and poses == {} and image.shape == (480, 848, 3)


def test_camera_rejects_unsuitable_clock_and_exposure_skew():
    def frame(stamp, domain='global'):
        return SimpleNamespace(get_timestamp=lambda: stamp, get_frame_timestamp_domain=lambda: domain)

    assert _pair_time(frame(100000), frame(100002), 'global', 100.02) == (True, 100.001)
    assert _pair_time(frame(1, 'hardware'), frame(2, 'hardware'), 'global', 100) == (True, None)
    assert _pair_time(frame(100000), frame(100016), 'global', 100.02) == (False, None)
    assert _pair_time(frame(100000), frame(100000), 'global', 110.) == (True, None)


def test_single_camera_owner_and_stop_release_the_reader(monkeypatch):
    left, right, rig, _ = _images()
    closed = threading.Event()
    ready = threading.Event()

    def frames(stop):
        try:
            yield left, right, rig, 100.
            ready.set()
            stop.wait(3)
        finally:
            closed.set()

    monkeypatch.setattr(visual_camera, '_real_frames', frames)
    camera = visual_camera.VisualCamera()
    owner, other = object(), object()
    try:
        assert camera.start(owner)
        assert ready.wait(2)
        camera.stop(other)
        assert not camera.start(other)
        running, synced, error, seq, jpeg, ids = camera.snapshot(owner)
        assert running and synced and not error and jpeg and ids == (17,)
        assert [row.sequence for row in camera.frames(owner, seq - 1)] == [seq]
        assert camera.frames(owner, seq) == camera.frames(other, 0) == ()
        camera.stop(owner)
    finally:
        camera.close()
    assert closed.is_set() and not camera.snapshot(owner)[0]


def _encoder(stamp, raw, arrival, mask=(1 << 21) - 1):
    return FeedbackFrame('encoder_raw', stamp, (raw,) * 21, mask, arrival, stamp)


def test_visual_recording_matches_exposure_and_handles_wrap_and_occlusion():
    capture = VisualRecording(17, {3: 42, 4: 32}, ((16370,) * 21, (1000,) * 21), 99.99)
    palm, tip = np.eye(4), np.eye(4)
    palm[:3, :3] = cv2.Rodrigues(np.array([.2, -.1, .3]))[0]
    palm[:3, 3], tip[:3, 3] = (.02, .03, .5), (.04, .05, .6)
    frame = VisualFrame(7, 100.010, {17: palm, 42: tip})
    capture.observe([_encoder(0xfffffff8, 16380, 100.)], [frame, frame])
    assert capture.samples == {3: [], 4: []}
    capture.observe([_encoder(12, 6, 100.024)], [])
    [(counts, transform)] = capture.samples[3]
    assert counts == pytest.approx([15.] * 4)
    np.testing.assert_allclose(transform, np.linalg.inv(palm) @ tip)
    assert not capture.samples[4]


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


def test_visual_fit_is_unconstrained_and_improves_independent_end_of_trajectory():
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
    assert result['k'][joints[0]] / base[joints[0], 5] == pytest.approx(1.2, abs=.003)
    assert result['k'][0] == result['base_k'][0] and model.names[0] not in result['origins']
    metrics = result['metrics'][3]
    assert metrics['holdout'] == 8
    assert metrics['after'][0] < metrics['before'][0] * .05
    assert metrics['after'][1] < metrics['before'][1] * .05
