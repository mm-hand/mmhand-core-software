"""Manual press → session-scoped wind → confirmed single-motor torque off, without hardware."""
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from _conftest_support import wait_operation
from desktop.core import protocol as p
from desktop.core.host_calibration import config
from desktop.core.host_calibration.math import deg_to_encoder_count
from desktop.core.kinematics import joint_limits
from desktop.core.motor_mapping import MOTOR_TO_JOINT_INDEX


def live(state):
    for field in ('system_status_last_rx_ts', 'encoder_raw_last_rx_ts', 'servo_abs_last_rx_ts', 'servo_telem_last_rx_ts'):
        setattr(state, field, time.time())
        state.monotonic_received[field] = time.monotonic()


def device(hand, monkeypatch, motor=5, *, startup=False):
    """Real transaction gates and scope setup; loop back only the P4 protocol."""
    if not startup:  # Existing wind and cut tests begin after the reset-only press.
        hand._tightening_reset_pending = False
    s = hand.current_state
    j = MOTOR_TO_JOINT_INDEX[motor]
    s.can_link_online = s.has_p4_time = s.has_active_scope_status = True
    s.has_servo_angle_data = s.has_servo_route_status = s.has_product_fingerprint = True
    s.product_fingerprint = dict(device_id='0123456789ABCDEF', protocol_version=p.HOST_PROTOCOL_VERSION)
    s.system_status_p4_time_ms = s.servo_feedback_p4_time_ms = s.servo_telem_p4_time_ms = s.p4_time_ms
    s.servo_online_bitmap = s.servo_route_controllable_bitmap = s.servo_logical_range_valid_bitmap = (1 << 27) - 1
    s.servo_online = s.servo_telem_online = [True] * 27
    s.servo_logical_range_min = [-30719] * 27
    s.servo_logical_range_max = [30719] * 27
    s.servo_angles[motor] = 1000
    s.encoders[j].raw_error = False
    lo, hi = joint_limits()[j]
    span = deg_to_encoder_count(hi - lo)
    pair = (14336, (14336 + span) % 16384)
    s.encoders[j].raw_sensor = pair[1]
    s.has_manual_reference_status = s.manual_reference_committed = True
    s.manual_reference_valid_bitmap = 1 << j
    s.manual_reference_min_raw[j], s.manual_reference_max_raw[j] = pair
    hand._manual_saved_pairs[j] = pair
    live(s)
    comm = Mock(servo_config_errors={})
    monkeypatch.setattr(hand._controller, 'comm', comm)
    comm.wait_for_ack.return_value = (0, 0, p.PROTO_ACK_STATUS_OK)
    sim = SimpleNamespace(held=True, commands=[], targets=[], on_scope=None, on_target=None, on_release=None)

    def idle():
        s.control_enabled, s.servo_target_owner = False, 0
        s.system_state = p.SYSTEM_STATE_IDLE
        live(s)

    def cut(status=1, *, release=True):
        s.manual_cut_session = sim.commands[2][1]
        s.manual_cut_motor = motor
        s.manual_cut_status = status
        s.monotonic_received['manual_cut_result_rx_ts'] = time.monotonic()
        if release:
            idle()

    sim.cut, sim.idle = cut, idle

    def send(command):
        sim.commands.append(command)
        live(s)
        if command == 'stop' and hand._application_closed:
            return True  # Fixture teardown closes the controller.
        if command == 'reset':
            s.system_state = p.SYSTEM_STATE_UNCONTROLLABLE
            s.system_status_p4_time_ms += 1
        elif command == 'start':
            s.system_state = p.SYSTEM_STATE_READY
        elif command[0] == 'active_scope':
            _, s.active_motor_mask, s.active_joint_mask, s.require_can_feedback = command
            if sim.on_scope:
                sim.on_scope()
        elif command[0] == 'manual_tighten':
            _, session, token, selected, position, speed, acc = command
            assert selected == motor and session == sim.commands[2][1]
            s.control_mode = p.ControlMode.DIRECT_MOTOR.value
            s.system_state = p.SYSTEM_STATE_RUN_DIRECT
            s.control_enabled = True
            s.servo_target_owner = p.SERVO_TARGET_OWNER_CONTROL
            s.has_direct_target_result = True
            s.direct_target_token = token
            s.direct_target_requested_mask = s.direct_target_applied_mask = 1 << motor
            s.direct_target_status = 2
            s.monotonic_received['direct_target_result_rx_ts'] = time.monotonic()
            sim.targets.append(position)
            if sim.on_target:
                sim.on_target(len(sim.targets))
        elif command[0] == 'manual_torque_off':
            assert command == ('manual_torque_off', sim.commands[2][1], motor)
            if sim.on_release:
                sim.on_release()
            elif s.manual_cut_session != command[1]:
                cut()
        else:
            pytest.fail(f'Unexpected command {command!r}')
        return True

    comm.send_command.side_effect = send
    sim.start = lambda: hand.request_manual_tightening(motor, held=lambda: sim.held)
    sim.finish = lambda: wait_operation(hand, sim.start())
    return s, sim


@pytest.mark.parametrize('initial, ack', [(p.SYSTEM_STATE_READY, p.PROTO_ACK_STATUS_OK),
                                          (p.SYSTEM_STATE_UNCONTROLLABLE, p.PROTO_ACK_STATUS_QUEUED)])
def test_first_press_resets_only_once_across_joints_and_reconnect(hand, monkeypatch, initial, ack):
    s, first = device(hand, monkeypatch, startup=True)
    s.system_state = initial
    hand.comm.wait_for_ack.return_value = (p.CMD_RESET, 0, ack)
    assert hand.application_snapshot()['tightening_reset_pending']
    assert not hand.request_manual_tightening(5, held=lambda: True, reset_only=False).accepted
    result = first.finish()
    assert result['status'] == 'SUCCESS' and 'Release' in result['message']
    assert first.held and first.commands == ['reset'] and not first.targets
    assert hand.comm.wait_for_ack.call_args.args == (p.CMD_RESET,)
    assert not hand.application_snapshot()['tightening_reset_pending']
    assert not hand.request_manual_tightening(5, held=lambda: True, reset_only=True).accepted
    assert first.commands == ['reset']  # A second tab with a stale RESET button cannot move.

    first.held = False
    hand._controller._servo_abs_zero_connection_generation += 1
    _, second = device(hand, monkeypatch, motor=7, startup=True)
    second.on_scope = second.idle  # Only the new press may ask P4 to reevaluate state 0.
    second.on_target = lambda n: setattr(second, 'held', False)
    assert second.finish()['status'] == 'SUCCESS'
    assert second.commands[:2] == [('active_scope', 1 << 7, 1 << MOTOR_TO_JOINT_INDEX[7], False), 'start']
    assert second.targets == [1000] and second.commands[-1][0] == 'manual_torque_off'
    hand.stop.assert_not_called()


@pytest.mark.parametrize('new_status', [False, True])
def test_startup_reset_needs_a_new_status_even_on_one_windows_tick(hand, monkeypatch, new_status):
    from desktop.core import application_actions
    s, sim = device(hand, monkeypatch, startup=True)
    clock = Mock(wraps=time)
    clock.monotonic.return_value = s.received_at('system_status_last_rx_ts')
    monkeypatch.setattr(application_actions, 'time', clock)
    monkeypatch.setattr(hand, '_wait_application', lambda predicate, epoch: predicate(hand.get_state_snapshot()))

    def reset(command):
        sim.commands.append(command)
        s.system_state = p.SYSTEM_STATE_UNCONTROLLABLE  # Even the ACK alone sets this.
        if new_status:
            s.system_status_p4_time_ms += 1
        return True

    hand.comm.send_command.side_effect = reset
    assert sim.finish()['status'] == ('SUCCESS' if new_status else 'FAILED')
    assert sim.commands == ['reset'] and hand._tightening_reset_pending is not new_status


@pytest.mark.parametrize('change', ['release', 'stop', 'owner', 'fault', 'reconnect'])
def test_startup_reset_rechecks_press_and_device_at_send(hand, monkeypatch, change):
    s, sim = device(hand, monkeypatch, startup=True)

    def interrupt():
        if change == 'release': sim.held = False
        if change == 'stop': hand.stop_motion()
        if change == 'owner': s.servo_target_owner = 1
        if change == 'fault': s.system_fault_bitmap = 1
        if change == 'reconnect': hand._controller._servo_abs_zero_connection_generation += 1

    hand.comm.invalidate_pending_direct_commands.side_effect = interrupt
    assert sim.finish()['status'] == 'FAILED'
    assert sim.commands == [] and hand.application_snapshot()['tightening_reset_pending']
    hand.comm.wait_for_ack.assert_not_called()


@pytest.mark.parametrize('failure', ['not_queued', 'no_ack', 'rejected', 'stale', 'owner', 'fault',
                                     'stop', 'reconnect', 'changed_device'])
def test_failed_startup_reset_never_starts_or_consumes_the_next_press(hand, monkeypatch, failure):
    s, sim = device(hand, monkeypatch, startup=True)
    comm = hand.comm
    send = comm.send_command.side_effect
    if failure == 'not_queued':
        comm.send_command.side_effect = lambda cmd: False

    def ack(command, **kwargs):
        assert command == p.CMD_RESET
        if failure == 'no_ack': return None
        if failure == 'stale': s.monotonic_received['system_status_last_rx_ts'] -= 1
        if failure == 'owner': s.servo_target_owner = 1
        if failure == 'fault': s.system_fault_bitmap = 1
        if failure == 'stop': hand.stop_motion()
        if failure == 'reconnect': hand._controller._servo_abs_zero_connection_generation += 1
        if failure == 'changed_device': s.product_fingerprint['device_id'] = 'FEDCBA9876543210'
        return (command, 0, 1 if failure == 'rejected' else p.PROTO_ACK_STATUS_OK)

    comm.wait_for_ack.side_effect = ack
    monkeypatch.setattr(hand, '_wait_application',
                        lambda predicate, epoch: epoch == hand._application_epoch and predicate(hand.get_state_snapshot()))
    assert sim.finish()['status'] == 'FAILED'
    if failure == 'not_queued':
        comm.wait_for_ack.assert_not_called()
    assert sim.commands == ([] if failure == 'not_queued' else ['reset'])
    assert hand.application_snapshot()['tightening_reset_pending'] and not sim.targets
    if failure == 'stop':
        assert hand._estop_requested_at
        assert sim.finish()['status'] == 'FAILED' and sim.commands == ['reset']
        return

    sim.held = False
    comm.send_command.side_effect = send
    comm.wait_for_ack.side_effect = None
    sim.idle()
    s.system_fault_bitmap = 0
    sim.commands.clear()
    sim.held = True
    assert sim.finish()['status'] == 'SUCCESS'
    assert sim.commands == ['reset'] and not hand.application_snapshot()['tightening_reset_pending']


@pytest.mark.parametrize('response', ['ready', 'still_stopped', 'wrong_scope', 'released'])
def test_after_clear_faults_only_confirmed_idle_scope_can_start(hand, monkeypatch, response):
    s, sim = device(hand, monkeypatch)
    s.system_state = p.SYSTEM_STATE_UNCONTROLLABLE

    def scope():
        if response != 'still_stopped':
            s.system_state = p.SYSTEM_STATE_IDLE
        if response == 'wrong_scope':
            s.active_motor_mask |= 1 << 6
        if response == 'released':
            sim.held = False

    sim.on_scope = scope
    sim.on_target = lambda n: setattr(sim, 'held', False)
    result = sim.finish()
    if response == 'ready':
        assert result['status'] == 'SUCCESS' and sim.targets == [1000]
        assert sim.commands[-1] == ('manual_torque_off', sim.commands[2][1], 5)
    else:
        assert sim.commands == [('active_scope', 1 << 5, 1 << 4, False)]
    hand.stop.assert_not_called()


@pytest.mark.parametrize('motor', [5, 6, 7, 25])
def test_release_cuts_only_selected_motor_without_an_abs_hold(hand, monkeypatch, motor):
    s, sim = device(hand, monkeypatch, motor)
    s.direct_target_token = 1
    s.manual_cut_session = 2
    monkeypatch.setattr('desktop.core.tightening_session.randbits', lambda bits: 0xffffffff if motor == 25 else 0)
    if motor == 5:
        s.servo_load[6] = -200  # The other tendon is tight at the endpoint.
    def release(n):
        if n == 2:
            sim.held = False
            s.servo_angles[motor] = 1000 + 2 * config.shorten_sign(motor)
    sim.on_target = release
    result = sim.finish()
    assert result['status'] == 'SUCCESS', result
    assert sim.commands[:2] == [('active_scope', 1 << motor, 1 << MOTOR_TO_JOINT_INDEX[motor], False), 'start']
    assert len(sim.targets) == 2 and sim.targets[0] == 1000
    assert 0 < (sim.targets[1] - 1000) * config.shorten_sign(motor) <= 40
    session = sim.commands[2][1]
    assert session not in (0, 1, 2)
    assert sim.commands[2] == ('manual_tighten', session, session, motor, 1000, 400, 20)
    next_token = (session + 1) & 0xffffffff or 1
    assert sim.commands[3] == ('manual_tighten', session, next_token, motor, sim.targets[1], 400, 20)
    assert sim.commands[4:] == [('manual_torque_off', session, motor)]
    assert not hand._manual_transaction_active and not hand._estop_requested_at
    hand.stop.assert_not_called()


@pytest.mark.parametrize('motor', [10, 11])
def test_j08_span_warning_allows_manual_tightening_and_release(hand, monkeypatch, motor):
    s, sim = device(hand, monkeypatch, motor)
    pair = (2100, 5075)  # 2975 measured counts vs 4096 in the URDF.
    s.manual_reference_min_raw[8], s.manual_reference_max_raw[8] = pair
    hand._manual_saved_pairs[8] = pair
    s.encoders[8].raw_sensor = 3576
    row = hand.application_snapshot()['joints'][8]
    assert row['joint_quality'] == ['OFFSET'] and row['difference'] == 1121

    sim.on_target = lambda n: setattr(sim, 'held', n < 2)
    result = sim.finish()
    assert result['status'] == 'SUCCESS', result
    assert len(sim.targets) == 2 and (sim.targets[1] - sim.targets[0]) * config.shorten_sign(motor) > 0
    assert sim.commands[-1] == ('manual_torque_off', sim.commands[2][1], motor)
    hand.stop.assert_not_called()


@pytest.mark.parametrize('block', ['owner', 'stop', 'fault', 'busy', 'ros', 'replay', 'identity', 'draft',
                                   'uncommitted', 'wrong_pair', 'invalid_pair', 'encoder', 'can', 'telem', 'unknown',
                                   'offline', 'stale_abs', 'no_range', 'own_load', 'released'])
@pytest.mark.parametrize('startup', [True, False])
def test_preflight_never_takes_over_or_resets(hand, monkeypatch, block, startup):
    s, sim = device(hand, monkeypatch, startup=startup)
    if block == 'owner': s.servo_target_owner = 1
    if block == 'stop': hand._estop_requested_at = time.time()
    if block == 'fault': s.system_fault_bitmap = 1
    if block == 'busy': hand._manual_transaction_active = True
    if block == 'ros': hand._ros2_output_armed = True
    if block == 'replay': hand._replay_motion_active = True
    if block == 'identity': s.has_product_fingerprint = False
    if block == 'draft': hand._manual_drafts[4] = dict(status='DRAFT')
    if block == 'uncommitted': s.manual_reference_committed = False
    if block == 'wrong_pair': s.manual_reference_max_raw[4] += 1
    if block == 'invalid_pair':
        s.manual_reference_max_raw[4] = s.manual_reference_min_raw[4]
        hand._manual_saved_pairs[4] = (14336, 14336)
    if block == 'encoder': s.encoder_raw_p4_time_ms -= 301
    if block == 'can': s.can_link_online = False
    if block == 'telem': s.servo_telem_online[6] = False
    if block == 'unknown': s.multi_turn_unknown_bitmap = 1 << 5
    if block == 'offline': s.servo_online_bitmap &= ~(1 << 6)
    if block == 'stale_abs': s.monotonic_received['servo_abs_last_rx_ts'] -= .51
    if block == 'no_range': s.servo_logical_range_valid_bitmap = 0
    if block == 'own_load': s.servo_load[5] = -(0x400 | 200)
    if block == 'released': sim.held = False
    start = sim.start()
    if start.accepted:
        assert wait_operation(hand, start)['status'] == 'FAILED'
    assert sim.commands == []
    hand.stop.assert_not_called()


def test_tightening_polls_can_share_one_windows_clock_tick(hand, monkeypatch):
    from desktop.core import tightening_session
    s, sim = device(hand, monkeypatch)
    # 两次接收之间 monotonic 不变。不能把较快的轮询判为反馈中断。
    clock = SimpleNamespace(monotonic=lambda: s.received_at('system_status_last_rx_ts'),
                            perf_counter_ns=time.perf_counter_ns)
    monkeypatch.setattr(tightening_session, 'time', clock)
    sim.on_target = lambda n: setattr(sim, 'held', n < 2)
    result = sim.finish()
    assert result['status'] == 'SUCCESS', result['message']
    assert len(sim.targets) == 2 and sim.commands[-1][0] == 'manual_torque_off'
    hand.stop.assert_not_called()


def test_threshold_cuts_once_even_if_load_drops_and_button_stays_down(hand, monkeypatch):
    s, sim = device(hand, monkeypatch)
    s.encoders[4].raw_sensor = 0
    def loaded(n):
        if n == 2:
            s.servo_load[5] = -(0x400 | 200)
            s.servo_angles[5] = 1003
    def cut():
        s.servo_load[5] = 0
        sim.cut()
    sim.on_target, sim.on_release = loaded, cut
    result = sim.finish()
    assert result['status'] == 'SUCCESS', result
    assert len(sim.targets) == 2 and sim.commands[-1][0] == 'manual_torque_off'
    assert not hand._manual_tightening.is_locked(4)
    hand.stop.assert_not_called()


@pytest.mark.parametrize('late_load', [False, True])
def test_unilateral_stall_monitors_after_release_locks_until_inspected(hand, monkeypatch, late_load):
    s, sim = device(hand, monkeypatch)
    s.encoders[4].raw_sensor = 0
    def jam(n):
        if n == 2:
            if not late_load:
                s.servo_load[5] = 200
            sim.cut(2)
    def after_cut():
        s.servo_load[5] = 200
    sim.on_target, sim.on_release = jam, after_cut
    snapshot = hand.get_state_snapshot
    def fresh_snapshot():
        live(s)
        return snapshot()
    monkeypatch.setattr(hand, 'get_state_snapshot', fresh_snapshot)
    result = sim.finish()
    assert 'Inspect' in result['message'] and result['status'] == 'FAILED'
    assert len(sim.targets) == 2 and sim.commands[-1] == ('manual_torque_off', sim.commands[2][1], 5)
    assert hand.application_snapshot()['joints'][4]['tightening_locked']
    s.servo_load[5] = 0
    for m in (5, 6):
        assert not hand.request_manual_tightening(m, held=lambda: True).accepted
    assert hand.confirm_tendon_inspection(4).accepted
    assert not hand.application_snapshot()['joints'][4]['tightening_locked']
    assert len(sim.targets) == 2
    hand.stop.assert_not_called()


@pytest.mark.parametrize('failure', ['stop', 'scope', 'owner', 'reconnect', 'status', 'requested', 'applied',
                                     'rejected', 'old_result', 'stale', 'disconnect', 'changed_device'])
def test_failure_still_cuts_without_crossing_stop_or_connection(hand, monkeypatch, failure):
    s, sim = device(hand, monkeypatch)
    monkeypatch.setattr(config, 'kHostTargetResultTimeoutMs', 60)
    def fail(n):
        if n != 2:
            return
        if failure == 'stop': hand.stop_motion()
        if failure == 'scope': s.active_motor_mask |= 1 << 6
        if failure == 'owner': s.servo_target_owner = 0
        if failure == 'reconnect': hand._controller._servo_abs_zero_connection_generation += 1
        if failure == 'status': s.direct_target_status = 3
        if failure == 'requested': s.direct_target_requested_mask |= 1 << 6
        if failure == 'applied': s.direct_target_applied_mask = 0
        if failure == 'rejected': s.direct_target_rejected_mask = 1 << 5
        if failure == 'old_result': s.monotonic_received['direct_target_result_rx_ts'] -= 1
        if failure == 'stale': s.encoder_raw_p4_time_ms -= 301
        if failure == 'disconnect': monkeypatch.setattr(hand, 'is_comm_connected', lambda: False)
        if failure == 'changed_device': s.product_fingerprint['device_id'] = 'FEDCBA9876543210'
    sim.on_target = fail
    result = sim.finish()
    assert result['status'] == 'FAILED', result
    assert len(sim.targets) == 2 and not hand._manual_transaction_active
    if failure in ('stop', 'reconnect', 'disconnect', 'changed_device'):
        assert sim.commands[-1][0] == 'manual_tighten'
    else:
        assert sim.commands[-1][0] == 'manual_torque_off'
    if failure == 'stop':
        hand.stop.assert_called_once()
    else:
        hand.stop.assert_not_called()


@pytest.mark.parametrize('failure', ['other_token', 'other_scope', 'other_owner', 'reconnected', 'no_result',
                                     'no_idle', 'wrong_session', 'wrong_motor', 'stale', 'stale_idle',
                                     'idle_only', 'abnormal', 'write_failed', 'fault', 'uncontrollable'])
def test_unconfirmed_release_only_stops_our_own_motion(hand, monkeypatch, failure):
    s, sim = device(hand, monkeypatch)
    monkeypatch.setattr(config, 'kHostTargetResultTimeoutMs', 60)

    def after_release():
        if failure == 'other_token': s.direct_target_token ^= 0xfff
        if failure == 'other_scope': s.active_motor_mask |= 1 << 6
        if failure == 'other_owner': s.servo_target_owner = 0
        if failure == 'reconnected': hand._controller._servo_abs_zero_connection_generation += 1
        if failure == 'idle_only': sim.idle()
        if failure == 'no_idle': sim.cut(release=False)
        if failure == 'write_failed': sim.cut(4, release=False)
        if failure == 'abnormal': sim.cut(3)
        if failure in ('wrong_session', 'wrong_motor', 'stale', 'stale_idle', 'fault', 'uncontrollable'):
            sim.cut()
            if failure == 'wrong_session': s.manual_cut_session ^= 1
            if failure == 'wrong_motor': s.manual_cut_motor = 6
            if failure == 'stale': s.monotonic_received['manual_cut_result_rx_ts'] -= 1
            if failure == 'stale_idle': s.monotonic_received['system_status_last_rx_ts'] -= 1
            if failure == 'fault': s.system_fault_bitmap = 1
            if failure == 'uncontrollable': s.system_state = p.SYSTEM_STATE_UNCONTROLLABLE

    sim.on_target = lambda n: setattr(sim, 'held', n < 2)
    sim.on_release = after_release
    result = sim.finish()
    assert result['status'] == 'FAILED' and not hand._manual_transaction_active, result
    assert len(sim.targets) == 2 and sim.commands[-1][0] == 'manual_torque_off'
    if failure in ('no_result', 'no_idle', 'write_failed'):
        hand.stop.assert_called_once()
    else:
        hand.stop.assert_not_called()


@pytest.mark.parametrize('first', ['idle', 'result'])
def test_idle_and_cut_can_arrive_in_either_order_without_ack(hand, monkeypatch, first):
    s, sim = device(hand, monkeypatch)
    sim.on_target = lambda n: setattr(sim, 'held', False)
    snapshot = hand.get_state_snapshot

    def release():
        hand.comm.wait_for_ack.return_value = None
        if first == 'idle':
            sim.idle()
        else:
            sim.cut(release=False)
        def delayed():
            state = snapshot()
            if first == 'idle':
                sim.cut(release=False)
            else:
                sim.idle()
            return state
        monkeypatch.setattr(hand, 'get_state_snapshot', delayed)
    sim.on_release = release
    result = sim.finish()
    assert result['status'] == 'SUCCESS', result
    assert s.manual_cut_status == 1 and not s.control_enabled
    hand.stop.assert_not_called()


@pytest.mark.parametrize('trigger', ['released', 'load', 'automatic', 'automatic_rejected', 'rejected_then_load'])
@pytest.mark.parametrize('step', [1, 2])
def test_exit_does_not_wait_for_target_result(hand, monkeypatch, trigger, step):
    s, sim = device(hand, monkeypatch)
    def pending(n):
        if n != step:
            return
        s.has_direct_target_result = False
        if trigger == 'released': sim.held = False
        if trigger == 'load': s.servo_load[5] = 200
        if trigger in ('automatic_rejected', 'rejected_then_load'):
            s.has_direct_target_result = True
            s.direct_target_status = 3
        if trigger in ('automatic', 'automatic_rejected'):
            sim.cut(2)
        if trigger == 'rejected_then_load':
            sim.on_release = lambda: sim.cut(2)
    sim.on_target = pending
    result = sim.finish()
    assert result['status'] == 'SUCCESS', result
    assert len(sim.targets) == step and sim.commands[-1][0] == 'manual_torque_off'
    hand.stop.assert_not_called()


def test_manual_timeout_cuts_without_automatic_restart(hand, monkeypatch):
    _, sim = device(hand, monkeypatch)
    monkeypatch.setattr(config, 'kPreloadTimeoutMs', 1)
    result = sim.finish()
    assert result['status'] == 'FAILED' and 'timed out' in result['message']
    assert sim.held and sim.targets == [1000]
    assert sim.commands[-1][0] == 'manual_torque_off'
    hand.stop.assert_not_called()


def test_tracks_previous_target_until_40_counts_then_cuts_at_limit(hand, monkeypatch):
    s, sim = device(hand, monkeypatch)
    def limit(n):
        if n == 8:
            s.motor_abs_limit_valid_bitmap = 1 << 5
            s.motor_abs_limit_min[5], s.motor_abs_limit_max[5] = 0, 1001
    sim.on_target = limit
    result = sim.finish()
    assert result['status'] == 'FAILED' and 'limit' in result['message']
    assert len(sim.targets) == 8 and sim.targets[0] == 1000
    assert sorted(sim.targets) == sim.targets and sim.targets[-2:] == [1040, 1040]
    assert sim.commands[-1][0] == 'manual_torque_off'
    hand.stop.assert_not_called()
