"""职责：沿用 P4 两手统一的 J 顺序：小指、无名指、中指、食指、拇指。
禁止依赖：界面、串口或手别配置。
"""
from .protocol import ENCODER_COUNT

JOINT_ORDER = tuple(range(ENCODER_COUNT))
