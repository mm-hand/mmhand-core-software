"""P4 和上位机的双向时钟对齐。

职责：用单调时钟计算往返延迟，给每批采样提供不可变的时间换算参数。
禁止依赖：不读写串口，不修改系统时钟或设备控制状态。
"""

from collections import deque
from dataclasses import dataclass
from threading import Lock
import sys
import time


# Python 3.12 on Windows can quantize time.time_ns() and monotonic_ns() to
# 15.625 ms. Pair QPC (perf_counter_ns) with precise UTC instead.
if sys.platform == "win32" and sys.version_info < (3, 13):
    import ctypes

    _precise_time = ctypes.windll.kernel32.GetSystemTimePreciseAsFileTime
    _precise_time.argtypes = [ctypes.POINTER(ctypes.c_uint64)]
    _precise_time.restype = None

    def unix_ns():
        ticks = ctypes.c_uint64()
        _precise_time(ctypes.byref(ticks))
        return (ticks.value - 116444736000000000) * 100
else:
    unix_ns = time.time_ns


@dataclass(frozen=True, slots=True)
class ClockMapping:
    p4_us: int
    host_monotonic_us: int
    host_unix_us: int
    rtt_us: int

    def monotonic_us(self, p4_us: int) -> int:
        return self.host_monotonic_us + p4_us - self.p4_us

    def unix_us(self, p4_us: int) -> int:
        return self.host_unix_us + p4_us - self.p4_us

    def unix_ms32(self, p4_ms: int) -> int:
        """按最近的 uint32 毫秒周期展开旧包尾，返回 Unix 微秒。"""
        anchor_ms = self.p4_us // 1000
        delta = ((p4_ms - anchor_ms + 0x80000000) & 0xFFFFFFFF) - 0x80000000
        return self.unix_us((anchor_ms + delta) * 1000)


class ClockSync:
    """每次心跳最多一个待答探测，选择最近 3 秒内排队延迟最小的样本。"""

    WINDOW_US = 3_000_000
    MAX_RTT_US = 50_000

    def __init__(self):
        self._lock = Lock()
        self._token = 0
        self._pending = None
        self._samples = deque(maxlen=8)

    def reset(self):
        with self._lock:
            self._pending = None
            self._samples.clear()

    def probe(self, sent_us: int) -> int:
        with self._lock:
            self._token = (self._token + 1) & 0xFFFFFFFF or 1
            self._pending = self._token, sent_us
            return self._token

    def accept(self, token: int, rx_us: int, tx_us: int, received_us: int, unix_us: int) -> bool:
        with self._lock:
            if self._pending is None or token != self._pending[0]:
                return False
            _, sent_us = self._pending
            self._pending = None
            elapsed = received_us - sent_us
            processing = tx_us - rx_us
            if not 0 <= processing <= elapsed <= self.MAX_RTT_US:
                return False
            # 两端分别取请求与响应的中点，RTT 排除 P4 处理时间。
            midpoint = (received_us + sent_us) // 2
            sample = ClockMapping((rx_us + tx_us) // 2, midpoint,
                                  unix_us - (received_us - midpoint), elapsed - processing)
            if self._samples:
                previous = self._samples[-1]
                # P4 重启或 PC 校时后，不得沿用调整前的最低 RTT 样本。
                if (sample.p4_us < previous.p4_us
                        or abs(previous.monotonic_us(sample.p4_us) - midpoint) > 100_000
                        or abs(previous.unix_us(sample.p4_us) - sample.host_unix_us) > 100_000):
                    self._samples.clear()
            self._samples.append(sample)
            return True

    def mapping(self, now_us: int) -> ClockMapping | None:
        with self._lock:
            while self._samples and now_us - self._samples[0].host_monotonic_us > self.WINDOW_US:
                self._samples.popleft()
            return min(self._samples, key=lambda item: item.rtt_us, default=None)
