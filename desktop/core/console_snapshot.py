"""Read-only console interpretation. No device commands or control decisions.

Quality thresholds mirror the existing calibration warning contract. Missing
measurements remain unknown; presentation labels never authorize motion.


职责：解释只读状态与质量标签。
线程：读取后端同步快照，不创建线程。
输入：后端快照及用户交互。
输出：只读显示字段。
状态所有权：不拥有设备状态，不授权控制。
禁止依赖：禁止依赖 UI 或改变硬件判据。
"""
import math
import time

from .electrical_status import can_state, joint_states
from .host_calibration.math import forward_encoder_delta, deg_to_encoder_count
from .host_calibration.config import joint_motors
from .joint_order import LEFT_ORDER, remap_mask
from .kinematics import joint_limits
from .motor_mapping import MOTOR_TO_JOINT_INDEX
from .calibration_snapshot import parse_mask
from .angle_mapping import MANUAL_SPAN_TOLERANCE_COUNTS, get_spec
from .data_models import resolve_joint_workspace_range
from .protocol import (
    ENCODER_COUNT,
    ServoOnlineCheck,
    DUAL_TENDON_JOINT_INDICES, ControlMode, SERVO_TARGET_OWNER_CONTROL,
    SYSTEM_STATE_RUN_FEEDBACK, SYSTEM_STATE_RUN_DIRECT,
    SYSTEM_STATE_JOINT_BEYOND_WORKSPACE,
)

_SYSTEM_STATE_LABELS = {
    0: 'Stopped', 1: 'Idle', 2: 'Running', 4: 'Retired Calib',
    5: 'Ready', 6: 'Direct', 8: 'Pull Joint into Workspace', 9: 'Joint Beyond Workspace',
}

# 指令被腱窗口夹住时，伺服停在端点内约 15 counts；30 counts 约 1°，用作“到达端点”判据。
MOTOR_LIMIT_REACH_COUNTS = 30


def servo_configuration(state, fresh, changes):
    motors = {}
    ready = pending = 0
    if fresh and state.has_servo_online_status:
        for m, status in enumerate(state.servo_online_check):
            if not state.servo_online_bitmap & (1 << m):
                continue
            bus = state.servo_route_bus[m]
            session = bus, state.servo_online_generation[m]
            change = changes.get(m)
            ready += status == ServoOnlineCheck.READY
            pending += status == ServoOnlineCheck.PENDING
            motors[f'M{m:02d}'] = dict(bus=bus, status=ServoOnlineCheck(status).name,
                changes=change[2] if change and change[:2] == session else '')
    return dict(ready=ready, pending=pending, failed=len(motors) - ready - pending, motors=motors)


def p4_state_badge(state, hand, fresh=True):
    """P4 状态编号，以及未就绪时的第一个越界关节；解释 Enable 为什么被拒。"""
    if not fresh or not getattr(state, 'has_system_status_data', False):
        return 'UNKNOWN'
    code = int(getattr(state, 'system_state', -1))
    label = f'{_SYSTEM_STATE_LABELS.get(code, str(code))} ({code})'
    if code in (2, 5, 6, 8):
        return label
    mapping_version = getattr(hand, '_workspace_mapping_version', 0)
    urdf_crc = getattr(hand, '_workspace_urdf_crc', 0)
    order = getattr(hand, '_joint_order', LEFT_ORDER)
    violation = ''
    for joint in range(ENCODER_COUNT):
        encoder = state.encoders[joint]
        value = encoder.current_angle_deg
        if encoder.angle_error or not isinstance(value, (int, float)) or not math.isfinite(value):
            continue
        spec = get_spec(joint)
        lo, hi = spec.urdf_range_deg
        workspace = resolve_joint_workspace_range(state, joint, lo, hi, mapping_version, urdf_crc)
        if not workspace.ready:
            return f'{label}: J{order[joint]:02d} {workspace.reason}'
        lo, hi = workspace.urdf_min_deg, workspace.urdf_max_deg
        if value < lo:
            violation = f'J{order[joint]:02d} low by {lo - value:.2f}°'
            break
        if value > hi:
            violation = f'J{order[joint]:02d} high by {value - hi:.2f}°'
            break
    return f'{label}: {violation}' if violation else label


def joint_quality(valid, span, urdf_span, draft_status='', fresh=True):
    if draft_status and draft_status not in ('SAVED', 'DRAFT'):
        return ['FAILED']
    if draft_status == 'DRAFT':
        return ['PENDING']
    if not fresh:
        return ['UNKNOWN']
    if not valid:
        return ['PENDING']
    if span is None or urdf_span is None:
        return ['UNKNOWN']
    return ['OFFSET' if abs(span - urdf_span) > MANUAL_SPAN_TOLERANCE_COUNTS else 'READY']


def motor_quality(valid, result, fresh=True, *, joint=None):
    if result and result.get('success') is False:
        return ['FAILED']
    if not fresh:
        return ['UNKNOWN']
    if not valid:
        return ['PENDING']
    if not result or result.get('success') is not True or not result.get('hasAssemblyWarningFields'):
        return ['UNKNOWN']
    if any(key not in result for key in ('autoMinOffsetCounts', 'autoMaxShortfallCounts', 'assemblyWarningReason')):
        return ['UNKNOWN']
    warnings = []
    reason = int(result.get('assemblyWarningReason', 0))
    if reason & 1:
        warnings.append('HIGH FRICTION' if joint in DUAL_TENDON_JOINT_INDICES else 'WEAK RETURN')
    if reason & 2:
        warnings.append('HIGH FRICTION')
    return list(dict.fromkeys(warnings)) or ['READY']


def calibration_status_badge(state, fresh=True):
    """Stable calibration completeness over the installed/manual joint scope.

    The denominator must not follow encoder_online_bitmap: CAN telemetry can
    briefly report a different set of encoders, which made the badge jump
    between 0/8 and 0/13. Manual endpoints and the loaded active scope define
    the joints that actually belong to this hand/calibration.
    """
    if not fresh:
        return 'UNKNOWN'
    if getattr(state, 'calib_status', '') in ('PENDING', 'RUNNING'):
        return 'CALIBRATING'
    count = len(getattr(state, 'encoders', []) or [])
    mask = (1 << count) - 1 if count else 0
    known = (
        int(getattr(state, 'manual_reference_valid_bitmap', 0) or 0)
        | int(getattr(state, 'active_joint_mask', 0) or 0)
    ) & mask
    if not known:
        return 'NEED CALIBRATION'
    auto = int(getattr(state, 'auto_calibration_valid_bitmap', 0) or 0) & known
    auto_count = auto.bit_count()
    known_count = known.bit_count()
    if auto_count == known_count:
        return f'READY {auto_count}/{known_count}'
    return f'NEED CALIBRATION {auto_count}/{known_count}'


def direct_zero_required(state, fresh=False):
    """Direct 页没有 motor calibration：没有任何电机 ABS 限位。

    用「没有 ABS 限位」而不是「全部电机 Turn Unknown」：P4 会按 JSON 锚点把
    部分电机恢复成已知，整手未标定时也常是「有的已知、有的未知」，按 Unknown
    判会漏掉真正缺标定的情况。归零后限位仍为空，弹窗由页面自己记「已提示」，
    标定载入（限位重新出现）后才会再次提示。
    """
    if not fresh or not int(getattr(state, 'servo_online_bitmap', 0) or 0):
        return False
    return not int(getattr(state, 'motor_abs_limit_valid_bitmap', 0) or 0)


def enrich_snapshot(hand, state, snapshot, now, fresh):
    control_known = fresh and state.has_active_scope_status
    control_active = state.control_enabled and state.servo_target_owner == SERVO_TARGET_OWNER_CONTROL
    feedback_active = (control_active and state.control_mode == ControlMode.JOINT_ANGLE.value
                       and state.system_state == SYSTEM_STATE_RUN_FEEDBACK)
    direct_active = (control_active and state.control_mode == ControlMode.DIRECT_MOTOR.value
                     and state.system_state == SYSTEM_STATE_RUN_DIRECT)
    snapshot['control_mode'] = ('UNKNOWN' if not control_known else
                                'FEEDBACK' if feedback_active else
                                'DIRECT' if direct_active else 'IDLE')
    for row in snapshot['joints']:
        j, draft = row['channel'], row['draft']
        row['feedback_control_status'] = ('UNKNOWN' if not control_known else
            'ENABLED' if feedback_active and state.active_joint_mask & (1 << j) else 'DISABLED')
        row['collision_detected'] = bool(fresh and state.feedback_collision_hold_bitmap & (1 << j))
        row['angle_out_of_workspace'] = bool(
            fresh and getattr(state.encoders[j], 'angle_out_of_workspace', False))
        result = state.joint_calib_results[j] or {}
        spec = get_spec(j)
        workspace = resolve_joint_workspace_range(
            state, j, spec.urdf_range_deg[0], spec.urdf_range_deg[1],
            hand._workspace_mapping_version, hand._workspace_urdf_crc)
        if workspace.ready:
            row['min'], row['max'] = workspace.urdf_min_deg, workspace.urdf_max_deg
        minimum, maximum = draft.get('min', row['manual_min']), draft.get('max', row['manual_max'])
        span = forward_encoder_delta(minimum, maximum) if row['manual_valid'] or {'min', 'max'} <= draft.keys() else None
        # 手动标定用桌面 URDF 的标称行程，不用 P4 控制范围或拟合后的工作区。
        urdf_min, urdf_max = joint_limits()[row['joint']]
        urdf_span = deg_to_encoder_count(urdf_max - urdf_min)
        quality = joint_quality(row['manual_valid'] or draft.get('status') == 'SAVED', span, urdf_span, hand._joint_transactions.get(j, draft.get('status', '')), fresh)
        saved_pair = hand._manual_saved_pairs.get(j)
        persisted = (draft.get('status') == 'SAVED' or state.manual_reference_committed and
                     hand._manual_saved_pairs.get(j) == (state.manual_reference_min_raw[j], state.manual_reference_max_raw[j]))
        persistence = (draft.get('status') or ('Saved' if persisted and row['manual_valid'] else
                       'Saved in JSON; not loaded in P4' if saved_pair and not row['manual_valid'] else
                       'RAM differs from saved JSON' if saved_pair else 'RAM / JSON unknown'))
        if row['manual_valid'] and quality[0] in ('READY', 'OFFSET') and not persisted:
            quality = ['UNKNOWN']
        motor_status = motor_quality(row['auto_valid'], result, fresh, joint=j)
        if draft and draft.get('status') != 'SAVED' or draft.get('status') == 'SAVED' and not row['auto_valid']:
            motor_status = ['PENDING']
        transaction = hand._motor_transactions.get(j)
        if transaction in ('FAILED', 'PENDING', 'CALIBRATING'):
            motor_status = [transaction]
        row.update(manual_min=minimum if 'min' in draft or row['manual_valid'] else None,
                   capture_status=hand._manual_capture_status.get(j, ''),
                   manual_max=maximum if 'max' in draft or row['manual_valid'] else None,
                   urdf_min=urdf_min, urdf_max=urdf_max,
                   span=span, urdf_span=urdf_span, difference=abs(span - urdf_span) if span is not None else None,
                   joint_quality=quality, motor_quality=motor_status, motors=list(joint_motors(j)),
                   auto_min=result.get('autoMinRaw'), auto_max=result.get('autoMaxRaw'),
                   auto_span=(result.get('autoSpanCounts')
                              or result.get('assemblyAutoSpanCounts')),
                   result=result,
                   json_status='Saved' if persisted and row['manual_valid'] else 'Unknown',
                   persistence=persistence,
                   encoder='FAULT' if fresh and state.encoder_fault_bitmap & (1 << j) else
                           'ONLINE' if fresh and state.has_encoder_health_status and state.encoder_online_bitmap & (1 << j) else 'UNKNOWN',
                   ros_target=getattr(hand, '_console_ros_targets', {}).get(j))
    for row in snapshot['motors']:
        m = row['motor']
        row['direct_control_status'] = ('UNKNOWN' if not control_known else
            'ENABLED' if direct_active and state.active_motor_mask & (1 << m) else 'DISABLED')
        limits = None
        if fresh and state.servo_logical_range_valid_bitmap & (1 << m):
            lo, hi = state.servo_logical_range_min[m], state.servo_logical_range_max[m]
            if state.motor_abs_limit_valid_bitmap & (1 << m):
                lo, hi = max(lo, state.motor_abs_limit_min[m]), min(hi, state.motor_abs_limit_max[m])
            if lo <= hi:
                limits = [lo, hi]
        row.update(joint=hand._joint_order[MOTOR_TO_JOINT_INDEX[m]], limits=limits,
                   motor_limit_reach=bool(
                       fresh and limits is not None and row.get('abs') is not None
                       and (row['abs'] <= limits[0] + MOTOR_LIMIT_REACH_COUNTS
                            or row['abs'] >= limits[1] - MOTOR_LIMIT_REACH_COUNTS)),
                   bus=state.servo_route_bus[m] if fresh and state.has_servo_route_status else None,
                   route=state.servo_route_state[m] if fresh and state.has_servo_route_status else None)
    snapshot['selected_motors'] = list(hand._selected_motors)
    trace = hand._replay_service.trace() if hand._replay_service else None
    snapshot['replay']['file'] = dict(name=trace.name, frames=trace.frame_count, duration_s=trace.duration_s,
        rate_hz=trace.average_hz, warnings=list(trace.warnings)) if trace else {}
    current_op = next((op for op in snapshot['operations'] if op['operation_id'] == hand._application_busy), {})
    snapshot['connections'] = {}
    comm = hand.tactile_comm
    link = comm.connection_diagnostics() if comm and callable(getattr(comm, 'connection_diagnostics', None)) else {}
    if not isinstance(link, dict):
        link = {}
    s3_received_at = link.get('last_valid_rx', getattr(hand._tactile_state, 'tactile_last_rx_ts', 0.0))
    # RX can publish after this snapshot captured `now`; that is fresh data.
    s3_age = max(0, int((now - s3_received_at) * 1000)) if s3_received_at else None
    p4_connected_at = float(getattr(hand, '_connected_at_monotonic', 0.0) or 0.0)
    for name, connected, port, age in (
        ('p4', hand.is_comm_connected(), getattr(hand.comm, 'port', ''), snapshot['diagnostics']['receive_age_ms']),
        ('s3', hand.is_tactile_serial_connected(), hand.tactile_port, s3_age)):
        pending = current_op.get('name', '').replace(' ', '').lower()
        transition = 'Connecting…' if pending in ('connect' + name, 'reconnect' + name) else 'Disconnecting…' if pending == 'disconnect' + name else ''
        in_use = hand.link_in_use(name)
        snapshot['connections'][name] = dict(connected=connected, in_use=in_use, port=port, age_ms=age if connected else None,
            label=transition or ('Disconnect' if in_use else 'Connect'), pending=bool(transition))
        snapshot['connections'][name]['data_status'] = ('Disconnected' if not connected else
            'Waiting for data' if age is None else 'Stale' if age > 600 else 'Online')
        if name == 's3' and connected and age is None and link.get('opened_at') and now - link['opened_at'] > 10:
            snapshot['connections'][name]['data_status'] = 'No valid frames' if link.get('bytes', 0) else 'No bytes received'
    connected_for = time.monotonic() - p4_connected_at if p4_connected_at else 0.0
    raw_age = now - state.encoder_raw_last_rx_ts if state.encoder_raw_last_rx_ts else None
    invalid = [joint for joint, encoder in enumerate(state.encoders) if encoder.raw_error]
    if state.has_encoder_health_status:
        invalid += [joint for joint in range(ENCODER_COUNT)
                    if state.encoder_fault_bitmap & (1 << joint) and joint not in invalid]
    snapshot['can'] = can_state(
        p4_online=hand.is_comm_connected() and fresh, connected_for_s=connected_for,
        has_raw=state.has_encoder_raw_data, raw_age_s=raw_age)
    states = joint_states(can_level=snapshot['can']['level'],
                          faults=[encoder.raw_fault for encoder in state.encoders],
                          invalid_joints=invalid)
    for row in snapshot['joints']:
        row['encoder_state'] = states[row['channel']]
    snapshot['recording'].update(enabled=hand._save_data, topics=list(hand._recording_topics),
        duration_s=max(0, now - hand._recording_started_at) if hand._recorder.is_running() else 0,
        error=hand._recording_error, finalizing=bool(hand._recording_thread and hand._recording_thread.is_alive()))
    fault_fresh = fresh and state.has_fault_status_data and 0 <= now - state.fault_status_last_rx_ts <= 0.6
    calibration_badge = calibration_status_badge(state, fresh)
    snapshot['badges'] = {
        'System': snapshot['device'], 'Calibration': calibration_badge,
        'P4': p4_state_badge(state, hand, fresh),
        'Overload': 'ACTIVE' if fault_fresh and any(state.servo_overload_fault) or fresh and state.has_servo_route_status and state.servo_bus_overload_mask else 'CLEAR' if fault_fresh and state.has_servo_route_status else 'UNKNOWN',
        'Collision': 'HOLD' if fresh and state.feedback_collision_hold_bitmap else 'ARMED' if fresh and state.feedback_collision_armed_bitmap else 'OFF' if fresh and state.has_feedback_collision_status else 'UNKNOWN',
        'Joint workspace': 'BEYOND' if fresh and (
            int(getattr(state, 'system_state', -1)) == SYSTEM_STATE_JOINT_BEYOND_WORKSPACE or
            any(getattr(encoder, 'angle_out_of_workspace', False)
                for encoder in getattr(state, 'encoders', []))) else 'CLEAR' if fresh else 'UNKNOWN',
        'Motor limit': 'REACH' if fresh and any(
            row.get('motor_limit_reach') for row in snapshot['motors']
        ) else 'CLEAR' if fresh else 'UNKNOWN',
        'Multi-turn': 'UNKNOWN' if not fresh or not state.has_connectivity_status or not state.servo_online_bitmap else 'MISSING' if state.multi_turn_unknown_bitmap & state.servo_online_bitmap else 'KNOWN'}
    snapshot['direct_zero_required'] = direct_zero_required(state, fresh)
    snapshot['motor_firmware_device'] = state.product_fingerprint.get('device_id', '')
    snapshot['motor_firmware_alerts'] = [
        dict(motor=m, generation=state.servo_online_generation[m],
             version=f'{state.servo_firmware_major[m]}.{state.servo_firmware_minor[m]}',
             bus=state.servo_route_bus[m])
        for m in range(27)
        if fresh and state.has_servo_online_status and state.servo_online_bitmap & (1 << m)
        and state.servo_online_check[m] == ServoOnlineCheck.UNSUPPORTED_FIRMWARE
    ]
    snapshot['import_preview'] = None
    for token, preview in hand._import_previews.items():
        payload = preview['payload']
        snapshot['import_preview'] = dict(token=token, name=preview['name'], saved_at=payload.get('saved_at_host_time', 'Unknown'),
            profile=payload.get('hand_profile', 'Unknown'),
            joints=remap_mask(parse_mask(payload.get('active_joint_mask')), hand._joint_order),
            manual_joints=remap_mask(parse_mask(payload.get('manual_reference_valid_bitmap')), hand._joint_order),
            motors=parse_mask(payload.get('active_motor_mask')))
    tactile = snapshot['tactile']
    tactile.update(level=state.tactile_data_level, modules=[])
    for f, finger in enumerate(state.tactile_data):
        for m, sensor in enumerate(finger.sensors):
            index = f * 3 + m
            age = now - state.tactile_module_last_rx_ts[index]
            valid = bool(state.tactile_module_valid_mask & (1 << index)) and 0 <= age <= 0.6
            tactile['modules'].append(dict(finger=f, module=m, valid=valid, age_ms=int(age * 1000) if state.tactile_module_last_rx_ts[index] else None,
                force=sensor.resultant.tolist() if valid else None,
                taxels=sensor.contact_forces.tolist() if valid and state.tactile_data_level == 'FULL' else None))
    snapshot['diagnostics']['routes'] = [dict(motor=m['motor'], bus=m['bus'], route=m['route'], online=m['online']) for m in snapshot['motors']]
    snapshot['diagnostics']['raw_warning_bitmap'] = state.calibration_warning_bitmap
    snapshot['diagnostics']['applied_output_margins'] = getattr(hand._controller, '_applied_output_margins', None)
    snapshot['diagnostics'].update(direct_reject_reason=state.direct_reject_reason,
        feedback_reject_reason=state.feedback_reject_reason, encoder_fault_bitmap=state.encoder_fault_bitmap,
        multi_turn_unknown_bitmap=state.multi_turn_unknown_bitmap,
        active_motor_mask=state.active_motor_mask, active_joint_mask=state.active_joint_mask,
        calibration_results=state.joint_calib_results, manual_reference_crc=state.manual_reference_crc)
    issues = [dict(id=f'p{i}', severity='Warning', channel='System', problem=text, details=text) for i, text in enumerate(snapshot['problems'])]
    if fault_fresh:
        for m, fault in enumerate(state.servo_overload_fault):
            if fault:
                issues.append(dict(id=f'overload-{m}', severity='Fault', channel=f'M{m:02d}', problem='OVERLOAD',
                    details=dict(trigger_load=state.servo_overload_trigger_load[m], guidance='Resolve the mechanical load before clearing faults.')))
    for row in snapshot['joints']:
        if row['encoder'] == 'FAULT':
            issues.append(dict(id=f"enc-{row['joint']}", severity='Fault', channel=f"J{row['joint']:02d}", problem='ENCODER FAULT', details='Check encoder wiring and communication.'))
        for status in dict.fromkeys(row['joint_quality'] + row['motor_quality']):
            if status in ('OFFSET', 'WEAK RETURN', 'HIGH FRICTION', 'FAILED'):
                issues.append(dict(id=f"{row['joint']}-{status}", severity='Fault' if status == 'FAILED' else 'Warning',
                    channel=f"J{row['joint']:02d}", problem=status, details=dict(manual_span=row['span'], urdf_span=row['urdf_span'],
                    difference=row['difference'], raw_result=row['result'], thresholds={'OFFSET': '>360', 'WEAK RETURN': '≥350', 'HIGH FRICTION': '≥300'},
                    guidance='Check installation, spring return, tendon routing and preload. Labels describe symptoms, not measured force.')))
    snapshot['issues'] = issues
    snapshot['stop_latched'] = bool(getattr(hand, '_estop_requested_at', 0.0))
    # Clear Faults 只在真有事可清时可用：急停锁存、P4 卡在 0（Uncontrollable）、
    # 或上报了非零故障位。其余时候按钮灰着，避免用户靠"点一下试试"猜状态。
    snapshot['p4_state_code'] = (
        int(getattr(state, 'system_state', -1))
        if fresh and getattr(state, 'has_system_status_data', False) else None)
    snapshot['fault_active'] = bool(fresh and getattr(state, 'system_fault_bitmap', 0))
    snapshot['clear_faults_applicable'] = bool(
        snapshot['stop_latched'] or snapshot['fault_active']
        or snapshot['p4_state_code'] == 0)
    from .user_issues import snapshot_issues
    snapshot['servo_config_errors'] = dict(getattr(hand.comm, 'servo_config_errors', {}))
    snapshot['user_issues'] = snapshot_issues(state, snapshot, fresh=fresh, order=hand._joint_order)
    config = servo_configuration(state, fresh, getattr(hand.comm, 'servo_config_changes', {}))
    for issue in snapshot['user_issues']:
        if issue['code'] == 'HOST_SERVO_CONFIG' and issue['scope'] in config['motors']:
            config['motors'][issue['scope']]['error'] = issue['detail']
    snapshot['diagnostics']['servo_configuration'] = config
    return snapshot
