"""D435 infrared tracking.

职责：双目 AprilTag 位姿、左图标注和相机生命周期。
禁止依赖：不操作机械手，不导入 UI。
"""
from collections import Counter, deque
from dataclasses import dataclass
from threading import Event, Lock, Thread
import time

import cv2
import numpy as np

from .contact_calibration import _levenberg_marquardt

# Detector corner order, in the tag's centered XY frame.
CORNERS = .025 * np.array([[-1., 1., 0.], [1., 1., 0.], [1., -1., 0.], [-1., -1., 0.]])
SIZE = (848, 480)


def stereo_pose(left, right, rig):
    """Fit the 50 mm square in left-camera coordinates from both images."""
    (kl, dl), (kr, dr), extr = rig
    u = cv2.undistortPoints(left.reshape(4, 1, 2), kl, dl).reshape(4, 2)
    v = cv2.undistortPoints(right.reshape(4, 1, 2), kr, dr).reshape(4, 2)
    hom = cv2.triangulatePoints(np.eye(3, 4), extr[:3], u.T, v.T)
    if not np.isfinite(hom).all() or np.any(abs(hom[3]) < 1e-9):
        return None
    points = (hom[:3] / hom[3]).T

    def in_front(p):
        return np.all(p[:, 2] > 0) and np.all(p @ extr[2, :3] + extr[2, 3] > 0)

    if not in_front(points):
        return None
    center = points.mean(axis=0)
    u, _, vh = np.linalg.svd(CORNERS.T @ (points - center))
    rotation = vh.T @ np.diag([1., 1., np.linalg.det(vh.T @ u.T)]) @ u.T

    def residual(x):
        rr = cv2.Rodrigues(extr[:3, :3] @ cv2.Rodrigues(x[:3])[0])[0]
        tr = extr[:3, :3] @ x[3:] + extr[:3, 3]
        a = cv2.projectPoints(CORNERS, x[:3], x[3:], kl, dl)[0].reshape(4, 2)
        b = cv2.projectPoints(CORNERS, rr, tr, kr, dr)[0].reshape(4, 2)
        return np.r_[(a - left).ravel(), (b - right).ravel()]

    x = np.r_[cv2.Rodrigues(rotation)[0].ravel(), center]
    x, _ = _levenberg_marquardt(residual, x, np.full(6, 1e-5), 10)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = cv2.Rodrigues(x[:3])[0], x[3:]
    rms = np.sqrt(np.mean(residual(x).reshape(2, 8) ** 2, axis=1))
    return T if np.all(rms <= 2.) and in_front(CORNERS @ T[:3, :3].T + x[3:]) else None


def track(left, right, rig, detector):
    draw = cv2.cvtColor(left, cv2.COLOR_GRAY2BGR)
    corners, markers, _ = detector.detectMarkers(left)
    ids = [] if markers is None else markers.ravel().tolist()
    poses = {}
    if ids:
        cv2.aruco.drawDetectedMarkers(draw, corners, markers)
    if ids and right is not None:
        corners_r, markers_r, _ = detector.detectMarkers(right)
        ids_r = [] if markers_r is None else markers_r.ravel().tolist()
        a, b = dict(zip(ids, corners)), dict(zip(ids_r, corners_r))
        counts, counts_r = Counter(ids), Counter(ids_r)
        for tag in a.keys() & b.keys():
            if counts[tag] != 1 or counts_r[tag] != 1:
                continue
            try:
                T = stereo_pose(a[tag].reshape(4, 2).astype(float), b[tag].reshape(4, 2).astype(float), rig)
            except (ValueError, cv2.error):
                continue
            if T is not None:
                poses[tag] = T
                cv2.drawFrameAxes(draw, *rig[0], cv2.Rodrigues(T[:3, :3])[0], T[:3, 3], .02)
    return draw, ids, poses


@dataclass(frozen=True)
class VisualFrame:
    sequence: int
    stamp: float | None  # SDK global clock, seconds on the same host epoch as P4 arrival
    poses: dict


def _pair_time(left, right, global_domain, now):
    a, b = left.get_timestamp(), right.get_timestamp()
    domain = left.get_frame_timestamp_domain()
    paired = domain == right.get_frame_timestamp_domain() and abs(a - b) <= 12
    stamp = (a + b) / 2000
    return paired, stamp if paired and domain == global_domain and abs(now - stamp) <= 1 else None


def _real_frames(stop):
    try:
        import pyrealsense2 as rs
    except ImportError as exc:
        raise RuntimeError('Install pyrealsense2 in the console Python environment.') from exc
    context = rs.context()
    device = next((d for d in context.query_devices() if 'D435' in d.get_info(rs.camera_info.name)), None)
    if device is None:
        raise RuntimeError('No RealSense D435 found.')
    sensor = device.first_depth_sensor()
    if sensor.supports(rs.option.global_time_enabled):
        sensor.set_option(rs.option.global_time_enabled, 1)
    pipeline = rs.pipeline(context)
    serial = device.get_info(rs.camera_info.serial_number)
    for (width, height), fps in ((SIZE, 30), ((640, 480), 30), ((640, 480), 15)):
        config = rs.config()
        config.enable_device(serial)
        for eye in (1, 2):
            config.enable_stream(rs.stream.infrared, eye, width, height, rs.format.y8, fps)
        if config.can_resolve(rs.pipeline_wrapper(pipeline)):
            break
    else:
        raise RuntimeError('D435 dual infrared is unavailable. Check USB bandwidth or close other camera apps.')
    profile = pipeline.start(config)
    try:
        if sensor.supports(rs.option.emitter_enabled):
            sensor.set_option(rs.option.emitter_enabled, 0)
        left, right = (profile.get_stream(rs.stream.infrared, i).as_video_stream_profile() for i in (1, 2))

        def camera(stream):
            intr = stream.get_intrinsics()
            if intr.model not in (rs.distortion.none, rs.distortion.brown_conrady,
                                  rs.distortion.modified_brown_conrady):
                raise ValueError(f'Unsupported IR distortion: {intr.model}')
            k = np.array([[intr.fx, 0., intr.ppx], [0., intr.fy, intr.ppy], [0., 0., 1.]])
            return k, np.array(intr.coeffs)

        ext = left.get_extrinsics_to(right)
        extr = np.eye(4)
        extr[:3, :3] = np.asarray(ext.rotation).reshape(3, 3, order='F')
        extr[:3, 3] = ext.translation
        rig = camera(left), camera(right), extr
        while not stop.is_set():
            pair = pipeline.wait_for_frames(1200)
            l, r = pair.get_infrared_frame(1), pair.get_infrared_frame(2)
            if l:
                paired, stamp = _pair_time(l, r, rs.timestamp_domain.global_time, time.time()) if r else (False, None)
                yield np.asanyarray(l.get_data()), np.asanyarray(r.get_data()) if paired else None, rig, stamp
    finally:
        pipeline.stop()


class VisualCamera:
    """The worker owns the SDK; one tab owns the connection."""

    def __init__(self):
        self._lock, self._stop = Lock(), Event()
        self._owner = self._thread = None
        self._sequence = 0
        self._frames = deque(maxlen=90)
        self._ids = set()
        self._jpeg = b''
        self._error = ''

    def start(self, owner):
        with self._lock:
            if self._thread is not None:
                return False
            self._owner = owner
            self._jpeg, self._error = b'', ''
            self._ids.clear()
            self._frames.clear()
            self._stop.clear()
            self._thread = Thread(target=self._work, name='visual-camera', daemon=True)
            self._thread.start()
            return True

    def stop(self, owner):
        with self._lock:
            if self._owner is owner:
                self._stop.set()

    def close(self):
        with self._lock:
            self._stop.set()
            thread = self._thread
        if thread is not None:
            thread.join(timeout=3)

    def snapshot(self, owner):
        with self._lock:
            if self._owner is not owner:
                return False, False, '', self._sequence, b'', ()
            running = self._thread is not None and not self._stop.is_set()
            synced = running and bool(self._frames) and self._frames[-1].stamp is not None
            return (running, synced, self._error, self._sequence,
                    self._jpeg if running else b'', tuple(sorted(self._ids)))

    def frames(self, owner, after):
        with self._lock:
            return tuple(f for f in self._frames if f.sequence > after) if self._owner is owner else ()

    def _work(self):
        error = ''
        try:
            params = cv2.aruco.DetectorParameters()
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), params)
            frames = _real_frames(self._stop)
            try:
                for left, right, rig, stamp in frames:
                    draw, ids, poses = track(left, right, rig, detector)
                    ok, jpeg = cv2.imencode('.jpg', draw)
                    with self._lock:
                        self._sequence += 1
                        self._frames.append(VisualFrame(self._sequence, stamp, poses))
                        self._ids.update(ids)
                        if ok:
                            self._jpeg = jpeg.tobytes()
            finally:
                frames.close()
        except Exception as exc:  # Show SDK errors without exiting the console.
            error = str(exc)
        finally:
            with self._lock:
                self._error, self._thread = error, None
