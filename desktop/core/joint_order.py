"""桌面关节 ↔ P4 通道。右手只交换四指分组，同一张表可双向查。"""

import re

LEFT_ORDER = tuple(range(21))
RIGHT_ORDER = (12, 13, 14, 15, 8, 9, 10, 11, 4, 5, 6, 7, 0, 1, 2, 3, 16, 17, 18, 19, 20)


def joint_order(hand_side):
    return RIGHT_ORDER if hand_side == 'right' else LEFT_ORDER


def remap_mask(mask, order):
    return sum(1 << channel for joint, channel in enumerate(order) if mask & (1 << joint))


def display_joint_labels(text, order):
    """标定服务已拼好的 Jxx 文本，原始事件和日志仍用 P4 编号。"""
    if order == LEFT_ORDER:
        return text
    return re.sub(r'\bJ([01]\d|20)\b', lambda m: f'J{order[int(m[1])]:02d}', text)
