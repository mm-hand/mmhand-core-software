"""触觉直连与 CAN 中继的同源校验。

职责：通过两路同时出现的同一轮触觉摘要，确认直连 S3 属于当前 P4。
禁止依赖：不读写设备，不用上位机到达时刻推算采样时间。
"""

import time


class TactileSummaryWindow:
    """每条链路由自己的 RX 线程写入，另一线程只读取不可变的近期摘要。"""

    def __init__(self):
        self.samples = ()

    def add(self, payload, timing):
        if timing is None or not timing.s3_us or not timing.p4_us:
            self.samples = ()
            return
        now = time.monotonic()
        if self.samples:
            _, s3_us, p4_us, _ = self.samples[-1]
            if timing.s3_us < s3_us or timing.p4_us < p4_us:
                self.samples = ()
        self.samples = (*self.samples[-9:], (now, timing.s3_us, timing.p4_us, bytes(payload)))

    def matches(self, other):
        # 任一串口都可能先收到。摘要含 seq、45 个轴值和模块有效位图。
        # 两板可能暂时采用相邻的 CAN 校时结果，所以允许 P4 估算相差 10 ms。
        cutoff = time.monotonic() - .25
        evidence = {data[0]: (s3, p4, data) for rx, s3, p4, data in other.samples if rx >= cutoff}
        matched = False
        for rx, s3, p4, data in self.samples:
            if rx < cutoff or data[0] not in evidence:
                continue
            other_s3, other_p4, other_data = evidence[data[0]]
            if s3 != other_s3 or data != other_data or abs(other_p4 - p4) > 10_000:
                return False
            matched = True
        return matched


def sample_key(timing):
    # 分片之间允许更新 PC 时钟映射，S3 采样本身的三个字段必须保持一致。
    if timing is not None:
        return timing.s3_us, timing.p4_us, timing.can_rtt_us
    return None
