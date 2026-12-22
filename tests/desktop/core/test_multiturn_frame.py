"""掉电后多圈对账：只平移选中电机的锚点与 LUT。"""

from copy import deepcopy

import pytest

from _bundle_helpers import add_auto
from desktop.core.calibration_snapshot import auto_limits, auto_result, empty_snapshot, get_joint
from desktop.core.multiturn_frame import shift_snapshot, turn_offset


@pytest.mark.parametrize('anchor,current,sign,offset', [
    (5402, 200, 1, 1), (5402, 2600, 1, 0),
    (3172, 1042, 1, 0), (2409, 205, 1, 0),
    (18109, 1725, 1, 4), (-488, 3607, 1, -1),
    (-5402, -200, -1, 0), (-5402, -2600, -1, 0),
    (0, 0, 1, 0), (0, 4095, 1, -1), (0, 1, -1, 0),
    (5402, -1, 1, 0), (5402, 0, 1, 1), (0, 4096, 1, 0),
    (6366, 7061, 1, 0),
    # 编码器抖动几十个计数不是丢整圈（2026-10-30 现场: anchor=1537 current=1538 曾被算成 -1）
    (1537, 1538, 1, 0), (2977, 2978, 1, 0), (1538, 1537, 1, 0),
    (1537, 1538, -1, 0), (1537, 1586, 1, 0), (1537, 1637, 1, -1),
])
def test_turn_offset_follows_release_direction(anchor, current, sign, offset):
    assert turn_offset(anchor, current, sign) == offset


def test_turn_offset_rejects_unknown_direction():
    with pytest.raises(ValueError):
        turn_offset(0, 0, 0)


def test_shift_moves_only_selected_anchors_and_lut_and_recomputes_limits():
    bundle = empty_snapshot()
    bundle['anchors'] = {'M12': 18109, 'M13': 5000, 'M26': 4096}
    joint = add_auto(bundle, 9, M12=[18000, 18080, 18109])
    joint['kinematics'] = dict(k=0.02, b=1, xyz=[1, 2, 3], rpy=[0, 0, 0])
    original = deepcopy(bundle)

    shifted = shift_snapshot(bundle, {12: 4, 26: 1})

    assert bundle == original
    assert shifted['anchors'] == {'M12': 1725, 'M13': 5000, 'M26': 0}
    expected = deepcopy(original['fingers'])
    expected['middle']['J09']['auto']['lut']['M12'] = [1616, 1696, 1725]
    assert shifted['fingers'] == expected
    result = auto_result(shifted, 9)
    assert auto_limits(result, (0, 0, 0))[12] == (1616, 1725)
    assert auto_limits(result, (20, 20, 0))[12] == (1596, 1745)


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('field', ['anchor', 'lut'])
def test_shift_refuses_one_count_beyond_servo_range_without_partial_changes(sign, field):
    bundle = empty_snapshot()
    value = sign * (30715 - 4096 + 1)
    bundle['anchors'] = {'M00': value if field == 'anchor' else 0}
    add_auto(bundle, 0, M00=[0, value if field == 'lut' else 100], M01=[100, 0])
    original = deepcopy(bundle)
    with pytest.raises(ValueError, match='M00'):
        shift_snapshot(bundle, {0: -sign})
    assert bundle == original


def test_dual_motor_columns_shift_independently_without_creating_anchors():
    bundle = empty_snapshot()
    add_auto(bundle, 0, M00=[8192, 8292], M01=[-4096, -3996])
    shifted = shift_snapshot(bundle, {0: 2, 1: -1})
    assert get_joint(shifted, 0)['auto']['lut'] == {'M00': [0, 100], 'M01': [0, 100]}
    assert not shifted['anchors']
