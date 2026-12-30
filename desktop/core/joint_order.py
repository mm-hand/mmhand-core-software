"""P4 已按电机拓扑统一左右手 J 编号：小指、无名指、中指、食指、拇指。"""
from .protocol import ENCODER_COUNT

JOINT_ORDER = tuple(range(ENCODER_COUNT))
