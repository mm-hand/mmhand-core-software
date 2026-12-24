"""职责：判断按住收绳、松手卸力及双腱卡滞。
禁止依赖：设备通信与 UI；仅消费采样并返回动作意图。
"""
from dataclasses import dataclass

from .angle_mapping import validate_manual_pair
from .host_calibration import config
from .host_calibration.math import forward_encoder_delta
from .kinematics import joint_limits


@dataclass(frozen=True)
class Sample:
    """One joint. Missing, offline or invalid channels must be None.

    saved_manual requires a fresh, committed pair matching the device. Idle
    excludes stale status, STOP, faults and any AUTO, Replay, ROS or control owner.
    Ages are those of the oldest required encoder/servo data, in milliseconds.
    """
    time_ms: int
    joint: int
    saved_manual: tuple[int, int] | None
    raw: int | None
    loads: dict[int, int | None]
    maintenance_idle: bool
    encoder_age_ms: int
    servo_age_ms: int

    def valid(self, motor):
        motors = config.joint_motors(self.joint)
        if (not self.maintenance_idle or motor not in motors or not self.saved_manual
                or not 0 <= self.encoder_age_ms <= config.kEncoderTrustedSampleMaxAgeMs
                or not 0 <= self.servo_age_ms <= config.kFeedbackReadyServoTimeoutMs
                or self.raw is None or not 0 <= self.raw < config.kCalibrationEncoderModulo
                or any(self.loads.get(m) is None for m in motors)):
            return False
        # URDF span mismatch is an installation warning, not a tightening limit.
        try:
            validate_manual_pair(*self.saved_manual)
        except ValueError:
            return False
        return True

    def taut(self, motor):
        return config.load_magnitude(self.loads[motor]) >= config.kTautLoadCounts

    def mid_travel(self):
        # Distance from Manual MIN, not signed model angle (four AA axes reverse).
        lo, hi = joint_limits()[self.joint]
        span = forward_encoder_delta(*self.saved_manual)
        travel = forward_encoder_delta(self.saved_manual[0], self.raw) * (hi - lo) / span
        if config.kEndToleranceDeg < travel < hi - lo - config.kEndToleranceDeg:
            return travel
        return None


@dataclass(frozen=True)
class Tighten:
    motor: int
    counts_per_sec: int

    def advance(self, target, measured, elapsed_ms, remainder):
        """按标定速度从上个目标积分，饱和时不积欠步数，也不反向放绳。"""
        sign = 1 if self.counts_per_sec > 0 else -1
        step, remainder = divmod(abs(self.counts_per_sec) * elapsed_ms + remainder, 1000)
        lead = (target - measured) * sign
        if lead > 40:
            raise RuntimeError('Motor fell more than 40 counts behind tightening target')
        return measured + sign * min(40, max(0, lead + step)), remainder


@dataclass(frozen=True)
class TorqueOff:
    motor: int


class ManualTightening:
    """One hand. Only a new press can produce a tightening intent."""

    def __init__(self):
        self._motor = None
        self._watch = None
        self._locked = set()

    @property
    def watching(self):
        return self._watch is not None

    def is_locked(self, joint):
        return joint in self._locked

    def press(self, motor: int, sample: Sample) -> Tighten | None:
        if (self._motor is not None or sample.joint in self._locked
                or not sample.valid(motor) or sample.taut(motor)):
            return None
        self._motor = motor
        self._last = sample
        params = config.default_auto_calibration_params(sample.joint)
        return Tighten(motor, config.shorten_sign(motor) * params.tightenSpeedCountsPerSec)

    def stop(self) -> TorqueOff | None:
        """Release, leave, cancel, loss of focus/connection, or global STOP."""
        motor = self._motor
        already_stopped = self._watch is not None
        self._motor = self._watch = None
        if motor is not None and not already_stopped:
            return TorqueOff(motor)
        return None

    def feedback(self, sample: Sample) -> TorqueOff | None:
        motor = self._motor
        if motor is None:
            return None
        if (sample.joint != self._last.joint or sample.saved_manual != self._last.saved_manual
                or not 0 < sample.time_ms - self._last.time_ms <= config.kEncoderTrustedSampleMaxAgeMs
                or not sample.valid(motor)):
            return self.stop()
        self._last = sample
        if not sample.taut(motor):
            if self._watch is not None:
                self.stop()  # Falling load ends observation, never restarts motion.
            return None

        # After the first high sample, observe without further pulling.
        motors = config.joint_motors(sample.joint)
        position = sample.mid_travel()
        if len(motors) != 2 or position is None or all(sample.taut(m) for m in motors):
            return self.stop()
        if self._watch is None:
            self._watch = sample.time_ms, 0, position, position
            return TorqueOff(motor)

        since, windows, low, high = self._watch
        low, high = min(low, position), max(high, position)
        if high - low > config.kEndStillDeg:
            return self.stop()
        # A cached encoder or load reading cannot count as another still window.
        observed = sample.time_ms - max(sample.encoder_age_ms, sample.servo_age_ms)
        if observed - since >= config.default_auto_calibration_params(sample.joint).windowMs:
            since, windows = observed, windows + 1
        if windows >= config.kEndStillWindows:
            self._locked.add(sample.joint)
            return self.stop()
        self._watch = since, windows, low, high
        return None

    def reset_after_inspection(self, joint: int):
        self._locked.discard(joint)
