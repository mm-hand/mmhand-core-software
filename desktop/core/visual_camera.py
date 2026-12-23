"""D435 infrared tracking.

职责：双目 AprilTag 位姿、左右红外预览标注和相机生命周期。
禁止依赖：不操作机械手，不导入 UI。
"""
from collections import Counter, defaultdict, deque
from contextlib import closing
from dataclasses import dataclass
from threading import Condition, Event, Thread
import time

import cv2
import numpy as np

from .contact_calibration import _levenberg_marquardt

# Detector corner order, in the tag's centered XY frame.
CORNERS = .025 * np.array([[-1., 1., 0.], [1., 1., 0.], [1., -1., 0.], [-1., -1., 0.]])
SIZE = (848, 480)
PREVIEW_WIDTH = 512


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


def _tag_detector():
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    dictionary.maxCorrectionBits = 1
    params = cv2.aruco.DetectorParameters()
    params.errorCorrectionRate = 1.0  # Use the full one-bit budget.
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return cv2.aruco.ArucoDetector(dictionary, params)


def _detect(image, detector):
    if image is None:
        return (), ()
    corners, markers, _ = detector.detectMarkers(image)
    ids = () if markers is None else tuple(markers.ravel().tolist())
    return corners, ids


def _unique_corners(corners, ids):
    counts = Counter(ids)
    return {tag: corner for tag, corner in zip(ids, corners) if counts[tag] == 1}


def _draw_eye(draw, image, detections, paired, jitter):
    h, w = draw.shape[:2]
    font = cv2.FONT_HERSHEY_SIMPLEX
    if image is None:
        cv2.putText(draw, 'No frame', (w // 2 - 40, h // 2 + 6), font, .55, (205, 205, 205), 1, cv2.LINE_AA)
        return
    height, width = image.shape
    if (height, width) != (h, w):
        image = cv2.resize(image, (w, h), interpolation=cv2.INTER_AREA)
    cv2.cvtColor(image, cv2.COLOR_GRAY2BGR, dst=draw)
    corners, ids = detections
    cyan = (255, 255, 0)

    def write(text, origin, scale, color):
        cv2.putText(draw, text, origin, font, scale, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(draw, text, origin, font, scale, color, 1, cv2.LINE_AA)

    scale = np.float32((w / width, h / height))
    marks = [corner.reshape(4, 2) * scale for corner in corners]
    occupied = [cv2.boundingRect(points) for points in marks]
    for tag, (x, y, dx, dy) in zip(ids, occupied):
        cx, cy = x + dx // 2, y + dy // 2
        text = f'id={tag}'
        (tw, th), base = cv2.getTextSize(text, font, .36, 1)
        write(text, (max(2, min(cx - tw // 2, w - tw - 2)), max(th + 2, min(cy + th // 2, h - base - 2))),
              .36, (0, 255, 0))

        value = jitter.get(tag)
        t, r = ('T --', 'R --') if value is None else (f'T {value[0]:.2f}', f'R {value[1]:.2f}')
        tw = max(cv2.getTextSize(line, font, .43, 1)[0][0] for line in (t, r))
        # Prefer a free side, then above/below for crowded or edge tags.
        u, v = max(3, min(cx - tw // 2, w - tw - 3)), max(3, min(cy - 15, h - 33))
        slots = [(x + dx + 7, v), (x - tw - 7, v), (u, y - 37), (u, y + dy + 7)]
        slots = [(a, b) for a, b in slots if 3 <= a <= w - tw - 3 and 3 <= b <= h - 33]

        def overlaps(slot):
            a, b = slot
            return sum(a < i + m + 6 and i < a + tw + 6 and b < j + n + 6 and j < b + 36
                       for i, j, m, n in occupied)

        a, b = min(slots, key=overlaps, default=(u, 3))
        occupied.append((a, b, tw, 30))
        write(t, (a, b + 10), .43, cyan)
        write(r, (a, b + 25), .43, (0, 160, 255))

    # Keep the actual refined vertices on top, with four fractional bits.
    for tag, points in zip(ids, marks):
        fixed = np.rint(points * 16).astype(np.int32)
        outline = cyan if tag in paired else (0, 128, 255)
        cv2.polylines(draw, [fixed], True, outline, 2, cv2.LINE_AA, shift=4)
        for point in fixed:
            cv2.circle(draw, point, 4 * 16, (0, 0, 0), -1, cv2.LINE_AA, shift=4)
            cv2.circle(draw, point, 3 * 16, (0, 255, 255), -1, cv2.LINE_AA, shift=4)


def _stereo_preview(left, right, left_tags, right_tags, paired, jitter):
    # Both streams use the same profile. A single JPEG keeps the eyes on the
    # same capture even when the browser skips frames or one eye is missing.
    height, width = (left if left is not None else right).shape
    w = min(width, PREVIEW_WIDTH)
    h = round(height * w / width)
    draw = np.zeros((h, 2 * w, 3), np.uint8)
    _draw_eye(draw[:, :w], left, left_tags, paired, jitter)
    _draw_eye(draw[:, w:], right, right_tags, paired, jitter)
    ok, jpeg = cv2.imencode('.jpg', draw, [cv2.IMWRITE_JPEG_QUALITY, 82,
                                         cv2.IMWRITE_JPEG_SAMPLING_FACTOR, cv2.IMWRITE_JPEG_SAMPLING_FACTOR_444])
    return jpeg.tobytes() if ok else b''


def _stereo_poses(pairs, rig):
    poses = {}
    for tag, (left, right) in pairs.items():
        try:
            T = stereo_pose(left.reshape(4, 2).astype(float), right.reshape(4, 2).astype(float), rig)
        except (ValueError, cv2.error):
            continue
        if T is not None:
            poses[tag] = T
    return poses


@dataclass(frozen=True)
class VisualFrame:
    sequence: int
    stamp: float | None  # driver timestamp, Unix seconds
    poses: dict


def _pair_time(left, right, key, now):
    if not left or not right:
        return None
    try:
        if not (left.supports_frame_metadata(key) and right.supports_frame_metadata(key)):
            return None
        a, b = left.get_frame_metadata(key), right.get_frame_metadata(key)
    except RuntimeError:
        return None
    # The Windows D435 backend reports Unix milliseconds.
    stamp = (a + b) / 2000
    return stamp if abs(a - b) <= 12 and abs(now - stamp) <= 1 else None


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
    backend_stamp = rs.frame_metadata_value.backend_timestamp
    pipeline = rs.pipeline(context)
    serial = device.get_info(rs.camera_info.serial_number)
    for (width, height), fps in ((SIZE, 30), ((640, 480), 30), ((640, 480), 15)):
        config = rs.config()
        config.enable_device(serial)
        for eye in (1, 2):
            config.enable_stream(rs.stream.infrared, eye, width, height, rs.format.y8, fps)
        try:
            profile = pipeline.start(config)
            break
        except RuntimeError as exc:
            last_error = exc
    else:
        raise RuntimeError(f'D435 dual infrared unavailable. Check USB bandwidth or close other camera apps. {last_error}') from last_error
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
            if l or r:
                stamp = _pair_time(l, r, backend_stamp, time.time())
                # Missing metadata disables fitting, not the available live views.
                yield (np.asanyarray(l.get_data()) if l else None,
                       np.asanyarray(r.get_data()) if r else None, rig, stamp)
    finally:
        pipeline.stop()


def _pose_rms(poses):
    poses = np.asarray(poses)
    t, r = poses[:, :3, 3], poses[:, :3, :3]
    # Project the mean onto SO(3), including when angles cross +/-180 degrees.
    u, _, vh = np.linalg.svd(r.mean(axis=0))
    mean = u @ np.diag([1., 1., np.linalg.det(u @ vh)]) @ vh
    cosine = ((r * mean).sum(axis=(1, 2)) - 1) / 2
    angles = np.degrees(np.arccos(np.clip(cosine, -1, 1)))
    return 1000 * np.linalg.norm(t.std(axis=0)), np.sqrt(np.mean(angles ** 2))


class _Jitter:
    def __init__(self):
        self.samples = deque()

    def add(self, now, pose):
        if not self.samples or now - self.samples[-1][0] >= .5:
            self.samples.clear()
            self.started = now
        self.samples.append((now, pose))
        while self.samples[0][0] < now - 1:
            self.samples.popleft()
        if now - self.started >= 1:
            return _pose_rms([pose for _, pose in self.samples])
        return None


class VisualCamera:
    """One tab owns the stream. Recording filters poses, never the preview."""

    def __init__(self):
        self._ready, self._stop = Condition(), Event()
        self._owner = self._thread = None
        self._recording = self._pending = None
        self._jitter = (0., {})
        self._sequence = 0
        self._frames = deque(maxlen=90)
        self._ids = set()
        self._preview = (0, b'')
        self._synced = False
        self._error = ''

    def _running(self, owner):
        return owner == self._owner and self._thread is not None and not self._stop.is_set()

    def start(self, owner):
        with self._ready:
            if self._thread is not None:
                return False
            self._owner = owner
            self._preview, self._synced, self._error = (0, b''), False, ''
            self._ids.clear()
            self._frames.clear()
            self._stop.clear()
            self._thread = Thread(target=self._work, name='visual-camera', daemon=True)
            self._thread.start()
            return True

    def stop(self, owner):
        with self._ready:
            if owner == self._owner:
                self._stop.set()
                self._ready.notify_all()

    def close(self):
        with self._ready:
            self._stop.set()
            self._ready.notify_all()
            thread = self._thread
        if thread is not None:
            thread.join(timeout=3)

    def snapshot(self, owner):
        with self._ready:
            if owner != self._owner:
                return False, False, '', False, ()
            running = self._running(owner)
            return (running, running and self._synced, self._error,
                    running and bool(self._preview[1]), tuple(sorted(self._ids)))

    def preview_frame(self, owner):
        """Latest side-by-side JPEG and its sequence, or None for a closed/foreign stream."""
        with self._ready:
            return self._preview if self._running(owner) else None

    def begin_recording(self, owner, palm, tips):
        with self._ready:
            if not self._running(owner) or not self._synced:
                return None
            self._recording = (palm, frozenset((palm, *tips)))
            self._frames.clear()
            return self._sequence

    def end_recording(self, owner):
        with self._ready:
            if owner == self._owner:
                self._recording = None

    def frames(self, owner, after):
        with self._ready:
            return tuple(f for f in self._frames if f.sequence > after) if owner == self._owner else ()

    def _fit_poses(self):
        try:
            histories = defaultdict(_Jitter)
            while True:
                with self._ready:
                    self._ready.wait_for(lambda: self._stop.is_set() or self._pending is not None)
                    if self._stop.is_set():
                        return
                    recording, sequence, stamp, received, pairs, rig = self._pending
                    self._pending = None
                poses = _stereo_poses(pairs, rig)
                values = {tag: histories[tag].add(received, pose) for tag, pose in poses.items()}
                with self._ready:
                    if self._stop.is_set():
                        return
                    self._jitter = received, values
                    if recording is not None and recording is self._recording:
                        palm, selected = recording
                        rows = {tag: pose for tag, pose in poses.items() if tag in selected}
                        if palm in rows and len(rows) > 1:
                            self._frames.append(VisualFrame(sequence, stamp, rows))
        except Exception as exc:
            with self._ready:
                self._error = str(exc)
                self._stop.set()

    def _work(self):
        poses = Thread(target=self._fit_poses, name='visual-poses', daemon=True)
        try:
            detector = _tag_detector()
            poses.start()
            with closing(_real_frames(self._stop)) as frames:
                for left, right, rig, stamp in frames:
                    with self._ready:
                        recording = self._recording
                    received = time.monotonic()
                    left_tags = _detect(left, detector)
                    right_tags = _detect(right, detector)
                    synced = stamp is not None and left is not None and right is not None
                    pairs = {}
                    if synced:
                        hits = _unique_corners(*left_tags)
                        other = _unique_corners(*right_tags)
                        pairs = {tag: (hits[tag], other[tag]) for tag in hits.keys() & other.keys()}
                    with self._ready:
                        if self._stop.is_set():
                            break
                        self._sequence += 1
                        sequence = self._sequence
                        self._synced = synced
                        self._ids.update(left_tags[1])
                        last, values = self._jitter
                        # Queue only owned corner arrays, never SDK frame buffers.
                        self._pending = (recording, sequence, stamp, received, pairs, rig) if pairs else None
                        if pairs:
                            self._ready.notify()
                    # A recent solve cannot vouch for a missing or ambiguous pair in this frame.
                    jitter = {tag: values[tag] for tag in pairs.keys() & values.keys()} if received - last < .5 else {}
                    jpeg = _stereo_preview(left, right, left_tags, right_tags, pairs, jitter)
                    with self._ready:
                        if jpeg:
                            self._preview = (sequence, jpeg)
        except Exception as exc:  # Show SDK errors without exiting the console.
            with self._ready:
                if not self._error:
                    self._error = str(exc)
        finally:
            with self._ready:
                self._stop.set()
                self._recording = self._pending = None
                self._jitter = (0., {})
                self._ready.notify_all()
            if poses.ident is not None:
                poses.join()
            with self._ready:
                self._thread = None
