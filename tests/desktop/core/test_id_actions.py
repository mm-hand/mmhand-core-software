"""Motor scanning, renumbering and operation state."""

from unittest.mock import Mock

import pytest
from _clock_helpers import stamp
from _conftest_support import wait_operation as finish

from desktop.core import protocol as p
from desktop.core.id_protocol import BEGIN, BUZZ, CAPABILITY, END, PROBE, RENAME
from desktop.core.protocol import HOST_PROTOCOL_VERSION

def test_motor_and_direct_s3_tactile_operations_are_available(hand):
    from desktop.core.comm_layer import TactileSerialComm
    assert set(hand.id_reset_snapshot()) == {'motor'}
    assert not hasattr(hand, 'request_tactile_renumber')
    assert not hasattr(TactileSerialComm, 'maintenance_request')

def test_calibrating_badge_follows_current_joint_and_stop_clears_it(hand):
    from desktop.core.calibration_workflow import CalibrationWorkflowEvent
    hand._calibration_operation_id='test-calibration'
    hand._application_busy='test-calibration'
    hand._application_operations.append(dict(operation_id='test-calibration',name='Selected-joint Calibration',status='RUNNING'))
    hand._motor_transactions.update({0:'PENDING',1:'PENDING'})
    hand._application_calibration_event(CalibrationWorkflowEvent(0,'joint_started',True,'starting',1,3))
    rows=hand.application_snapshot()['joints']
    assert rows[0]['motor_quality']==['CALIBRATING']
    assert rows[1]['motor_quality']==['PENDING']
    hand.stop_motion()
    assert hand.application_snapshot()['joints'][0]['motor_quality']==['FAILED']

class MotorDevice:
    def __init__(self):
        self.writes = []
        self.probes = []
        self.buzzes = []
        self.buzz_status = 0
        self.loads = dict(outbound_load=0, return_load=0)
        self.trip_loads = []
        self.inventory={(0,i) for i in range(5)}
        self.lose_result = False
    def is_connected(self): return True
    def disconnect(self): pass
    def send_command(self, _command): return True
    def maintenance_request(self,session,operation,bus=0,old_id=0,new_id=0,**kwargs):
        reply=dict(version=3,status=0,present=0,stage=0)
        if operation==CAPABILITY: reply['present']=1
        if operation==PROBE:
            self.probes.append((bus, old_id))
            reply['present']=int((bus,old_id) in self.inventory)
        if operation==BUZZ:
            self.buzzes.append((bus, old_id, new_id))
            reply['status'] = self.buzz_status
            if self.trip_loads:
                outbound, returning = self.trip_loads.pop(0)
                reply.update(outbound_load=outbound, return_load=returning)
            elif not self.buzz_status:
                reply.update(self.loads)
        if operation==RENAME:
            assert (bus,old_id) in self.inventory and (bus,new_id) not in self.inventory
            self.inventory.remove((bus,old_id)); self.inventory.add((bus,new_id))
            self.writes.append((bus,old_id,new_id))
            if self.lose_result:
                self.lose_result=False
                raise TimeoutError('lost result after EEPROM write')
        return reply

@pytest.fixture
def renumber_device(hand, monkeypatch):
    from desktop.core import calibration_snapshot

    invalidate = Mock()
    monkeypatch.setattr(calibration_snapshot, 'invalidate_calibration_snapshot_scope', invalidate)
    monkeypatch.setattr(hand._controller, '_invalidate_coordinate_anchors', Mock())
    state = hand._controller.current_state
    state.has_product_fingerprint = True
    state.product_fingerprint = dict(device_id='1234567890ABCDEF', protocol_version=HOST_PROTOCOL_VERSION)
    device = MotorDevice()
    hand._controller.comm = device
    return device, invalidate


def test_motor_scan_replaces_inventory_and_covers_both_ranges(hand, renumber_device, monkeypatch, tmp_path):
    from desktop.core import id_actions

    monkeypatch.setattr(id_actions, 'DEVICE_STATE_DIR', tmp_path, raising=False)
    old_journal = tmp_path / 'id_reset_1234567890ABCDEF.json'
    old_journal.write_text('invalid legacy record', encoding='utf-8')
    device, _ = renumber_device
    device.inventory = {(0, 0), (1, 30), (2, 31), (3, 253)}
    assert finish(hand, hand.request_id_scan())['status'] == 'SUCCESS'
    assert device.probes == [(bus, identifier) for bus in range(4) for identifier in range(31)]
    assert hand.id_reset_snapshot()['motor']['rows'] == [dict(bus=0, id=0), dict(bus=1, id=30)]

    device.inventory = {(2, 31), (3, 253)}
    device.probes.clear()
    stamp(hand._controller.current_state, 'system_status_last_rx_ts')
    assert finish(hand, hand.request_id_scan(253))['status'] == 'SUCCESS'
    assert device.probes == [(bus, identifier) for bus in range(4) for identifier in range(254)]
    assert hand.id_reset_snapshot()['motor']['rows'] == [dict(bus=2, id=31), dict(bus=3, id=253)]
    assert finish(hand, hand.request_motor_renumber({(2, 31): 31, (3, 253): 8}))['status'] == 'SUCCESS'
    assert device.writes == [(3, 253, 8)]
    assert old_journal.read_text(encoding='utf-8') == 'invalid legacy record'


@pytest.mark.parametrize('occupied', [(0, 31), (3, 31), (3, 15)])
def test_motor_renumber_rejects_an_unscanned_target(hand, renumber_device, occupied):
    device, _ = renumber_device
    device.inventory = {(0, 0)}
    finish(hand, hand.request_id_scan())
    device.inventory.add(occupied)
    result = finish(hand, hand.request_motor_renumber({(0, 0): occupied[1]}))
    assert result['status'] == 'FAILED'
    assert 'occupied' in result['message']
    assert not device.writes


def test_missing_source_stops_batch_before_any_write(hand, renumber_device):
    device, invalidate = renumber_device
    device.inventory = {(0, 1), (1, 2)}
    finish(hand, hand.request_id_scan())
    device.inventory.remove((1, 2))
    result = finish(hand, hand.request_motor_renumber({(0, 1): 3, (1, 2): 4}))
    assert result['status'] == 'FAILED'
    assert 'BUS1 ID2 did not answer' in result['message']
    assert not device.writes
    invalidate.assert_not_called()


def test_cycle_checks_only_its_bus_for_a_hidden_253(hand, renumber_device):
    device, _ = renumber_device
    device.inventory = {(0, 1), (0, 2), (0, 253), (2, 253)}
    finish(hand, hand.request_id_scan())
    targets = {(0, 1): 2, (0, 2): 1}
    result = finish(hand, hand.request_motor_renumber(targets))
    assert result['status'] == 'FAILED'
    assert 'ID 253 is occupied on BUS0' in result['message']
    assert 'Scan (0–253)' in result['message']
    assert not device.writes

    device.inventory.remove((0, 253))
    stamp(hand._controller.current_state, 'system_status_last_rx_ts')
    finish(hand, hand.request_id_scan())
    device.probes.clear()
    assert finish(hand, hand.request_motor_renumber(targets))['status'] == 'SUCCESS'
    assert device.writes == [(0, 1, 253), (0, 2, 1), (0, 253, 2)]
    assert [(bus, identifier) for bus, identifier in device.probes if identifier == 253] == [(0, 253)]


def test_lost_result_stops_batch_and_full_scan_allows_new_targets(hand, renumber_device):
    device, _ = renumber_device
    device.inventory = {(0, 1), (0, 2)}
    device.lose_result = True
    finish(hand, hand.request_id_scan())
    result = finish(hand, hand.request_motor_renumber({(0, 1): 2, (0, 2): 1}))
    assert result['status'] == 'FAILED'
    assert 'BUS0 ID1 → ID253' in result['message']
    assert 'Scan (0–253)' in result['message']
    assert device.writes == [(0, 1, 253)]
    assert not hand.id_reset_snapshot()['motor']['scanned']
    assert not hand.request_motor_renumber({(0, 1): 2, (0, 2): 1}).accepted

    device.inventory.remove((0, 2))
    stamp(hand._controller.current_state, 'system_status_last_rx_ts')
    finish(hand, hand.request_id_scan(253))
    assert hand.id_reset_snapshot()['motor']['rows'] == [dict(bus=0, id=253)]
    assert finish(hand, hand.request_motor_renumber({(0, 253): 5}))['status'] == 'SUCCESS'
    assert device.writes == [(0, 1, 253), (0, 253, 5)]
    assert device.inventory == {(0, 5)}


def test_unchanged_motor_missing_does_not_block_renumber(hand, renumber_device):
    device, invalidate = renumber_device
    device.inventory = {(2, 1), (2, 10), (2, 253)}
    finish(hand, hand.request_id_scan())
    device.probes.clear()
    device.inventory.remove((2, 10))

    result = finish(hand, hand.request_motor_renumber({(2, 1): 15, (2, 10): 10}))
    assert result['status'] == 'SUCCESS', result
    assert 'BUS2 ID10' in result['message']
    assert device.writes == [(2, 1, 15)]
    assert all(identifier != 253 for _, identifier in device.probes)
    invalidate.assert_called_once()
    assert hand.id_reset_snapshot()['motor']['rows'] == [dict(bus=2, id=15)]


def test_motor_buzz_v3_decodes_only_successful_measured_pulses():
    from desktop.core.id_protocol import MaintenanceChannel

    channel = MaintenanceChannel()
    assert BUZZ == 7
    tokens = set()

    def send(frame):
        assert len(frame) == 16 and frame[11:15] == bytes([7, 2, 7, 180])
        tokens.add(bytes(frame[3:7]))
        assert channel.feed(frame[3:-1] + bytes([0, 100, 3, 249]))
        return True

    reply = channel.request(send, 244, 1, BUZZ, 2, 7, 180)
    assert (reply['outbound_load'], reply['return_load']) == (200, 498)
    with pytest.raises(InterruptedError):
        channel.request(send, 244, 1, BUZZ, 2, 7, 180, cancelled=lambda: True)
    assert len(tokens) == 1
    for operation, status in [(BUZZ, 8), (PROBE, 0), (RENAME, 7)]:
        assert channel.feed(bytes(8) + bytes([operation, 2, 7, 0, status, 1, 3, 2]))
        result = channel.responses[0]
        assert (result['present'], result['stage']) == (1, 2)
        assert 'outbound_load' not in result and 'return_load' not in result


def test_motor_buzz_requires_a_scan(hand):
    device = MotorDevice()
    hand._controller.comm = device
    result = hand.request_motor_buzz(0, 3)
    assert not result.accepted and 'scan all buses' in result.message
    assert not device.buzzes


@pytest.mark.parametrize('condition, reason', [
    ('stop', 'STOP'), ('overload', 'fault'), ('enabled', 'control owner'), ('owner', 'control owner'),
    ('calibrating', 'stopped'), ('assembly', ''), ('can_offline', ''),
])
def test_motor_buzz_never_resets_or_takes_control(hand, renumber_device, condition, reason):
    device, _ = renumber_device
    finish(hand, hand.request_id_scan())
    hand._prepare_maintenance_switch = Mock(side_effect=AssertionError('Buzz must not auto-reset or switch control'))
    state = hand._controller.current_state
    state.system_state = p.SYSTEM_STATE_UNCONTROLLABLE
    state.control_enabled = False
    state.servo_target_owner = 0
    state.system_fault_bitmap = p.SYSTEM_FAULT_SERVO_OFFLINE | p.SYSTEM_FAULT_MULTITURN_UNKNOWN
    if condition == 'stop':
        hand._estop_requested_at = 1.0
    elif condition == 'overload':
        state.system_fault_bitmap |= p.SYSTEM_FAULT_OVERLOAD
    elif condition == 'enabled':
        state.control_enabled = True
    elif condition == 'owner':
        state.servo_target_owner = p.SERVO_TARGET_OWNER_CONTROL
    elif condition == 'calibrating':
        state.system_state = p.SYSTEM_STATE_CALIBRATION_RUNNING
    elif condition == 'can_offline':
        state.system_fault_bitmap |= p.SYSTEM_FAULT_CAN_OFFLINE
    device.send_command = Mock()
    device.maintenance_request = Mock(wraps=device.maintenance_request)
    result = finish(hand, hand.request_motor_buzz(0, 3))
    device.send_command.assert_not_called()  # no RESET or control_release
    if reason:
        assert result['status'] == 'FAILED' and reason in result['message']
        device.maintenance_request.assert_not_called()
    else:
        assert result['status'] == 'SUCCESS' and device.buzzes == [(0, 3, 180)]


def test_motor_buzz_does_not_repeat_after_a_fault_appears(hand, renumber_device):
    device, _ = renumber_device
    finish(hand, hand.request_id_scan())
    request = device.maintenance_request

    def fault_on_reply(session, operation, *args, **kwargs):
        result = request(session, operation, *args, **kwargs)
        if operation == BUZZ:
            hand._controller.current_state.system_fault_bitmap = p.SYSTEM_FAULT_OVERLOAD
        return result

    device.maintenance_request = Mock(side_effect=fault_on_reply)
    result = finish(hand, hand.request_motor_buzz(0, 3))
    assert result['status'] == 'SUCCESS' and 'Trip 1/1' in result['message']
    assert [call.args[1] for call in device.maintenance_request.call_args_list] == [BEGIN, BUZZ, END]


@pytest.mark.parametrize('side', ['left', 'right'])
def test_motor_buzz_runs_one_trip_on_one_address_in_one_session(side, monkeypatch, tmp_path, request):
    from _conftest_support import make_hand

    hand = make_hand(monkeypatch, tmp_path, hand_side=side)
    request.addfinalizer(hand.close_application)
    device = MotorDevice()
    device.inventory = {(0, 3), (2, 7)}
    hand._controller.comm = device
    finish(hand, hand.request_id_scan())
    device.maintenance_request = Mock(wraps=device.maintenance_request)
    result = finish(hand, hand.request_motor_buzz(2, 7))
    assert result['status'] == 'SUCCESS' and 'Trip 1/1' in result['message'], result
    assert device.buzzes == [(2, 7, 180)]
    assert not device.writes
    calls = device.maintenance_request.call_args_list
    assert [call.args[1] for call in calls] == [BEGIN, BUZZ, END]
    assert len({call.args[0] for call in calls}) == 1
    assert calls[1].kwargs['timeout'] == 15
    assert calls[0].kwargs.get('timeout', 2) == 2 and calls[-1].kwargs['timeout'] == 1


def test_motor_buzz_counts_trips_per_address_and_logs_each_result(hand, renumber_device, monkeypatch):
    device, _ = renumber_device
    device.inventory = {(0, 3), (0, 4), (1, 3)}
    finish(hand, hand.request_id_scan())
    log = Mock()
    monkeypatch.setattr('desktop.core.id_actions.log_session', log)

    def run(bus, identifier, load):
        device.trip_loads = [load]
        finish(hand, hand.request_motor_buzz(bus, identifier))
        assert not device.trip_loads
        return hand.id_reset_snapshot()['motor']['buzz_results'][f'BUS{bus} ID{identifier}']

    normal, high = (198, 198), (0, 200)
    assert run(0, 3, (200, 220))['high_count'] == 1
    assert run(0, 4, normal)['high_count'] == 0
    assert run(1, 3, normal)['high_count'] == 0
    assert run(0, 3, high)['high_count'] == 2
    assert run(0, 3, normal)['high_count'] == 0
    assert run(0, 3, high)['high_count'] == 1
    assert run(0, 3, high)['high_count'] == 2
    fault = run(0, 3, high)
    assert fault['fault'] and fault['verdict'] == 'FAULT — Replace motor'
    assert run(0, 3, normal)['high_count'] == 0
    assert log.call_count == len(device.buzzes) == 9
    messages = [call.args[1] for call in log.call_args_list]
    assert 'Trip 1/1 · BUS0 ID3: outbound=198, return=198; Normal' in messages
    assert 'Trip 1/1 · BUS0 ID3: outbound=0, return=200; FAULT — Replace motor' in messages


def test_motor_buzz_fault_after_three_clicks_allows_renumber(hand, renumber_device):
    device, _ = renumber_device
    device.inventory = {(0, 3)}
    device.loads['return_load'] = 200
    finish(hand, hand.request_id_scan())
    device.maintenance_request = Mock(wraps=device.maintenance_request)
    for _ in range(3):
        result = finish(hand, hand.request_motor_buzz(0, 3))
    assert 'FAULT — Replace motor' in result['message']
    assert [call.args[1] for call in device.maintenance_request.call_args_list] == [
        BEGIN, BUZZ, END, BEGIN, BUZZ, END, BEGIN, BUZZ, END]
    assert not device.writes
    assert finish(hand, hand.request_motor_renumber({(0, 3): 4}))['status'] == 'SUCCESS'
    assert not hand.id_reset_snapshot()['motor']['buzz_results']


@pytest.mark.parametrize('status, reason', [
    (2, 'latched STOP'), (3, 'upgrade P4 firmware'), (6, 'session expired'), (7, 'return failed'),
    (8, 'Insufficient travel or samples'), (9, 'Load protection stopped motion'),
    (0, 'Missing load measurements'),
])
def test_motor_buzz_failure_has_no_verdict_or_retry(hand, renumber_device, status, reason):
    device, _ = renumber_device
    finish(hand, hand.request_id_scan())
    device.trip_loads = [(200, 0)]
    finish(hand, hand.request_motor_buzz(0, 3))
    device.buzz_status = status
    del device.loads['return_load']
    device.maintenance_request = Mock(wraps=device.maintenance_request)
    result = finish(hand, hand.request_motor_buzz(0, 3))
    assert result['status'] == 'FAILED' and reason in result['message']
    assert [call.args[1] for call in device.maintenance_request.call_args_list] == [BEGIN, BUZZ, END]
    row = hand.id_reset_snapshot()['motor']['buzz_results']['BUS0 ID3']
    assert reason in row['error'] and 'verdict' not in row and row['high_count'] == 1


def test_motor_buzz_stop_discards_late_load_and_preserves_high_count(hand, renumber_device):
    device, _ = renumber_device
    finish(hand, hand.request_id_scan())
    device.trip_loads = [(200, 0), (0, 0)]
    finish(hand, hand.request_motor_buzz(0, 3))
    request = device.maintenance_request

    def stop_during_buzz(session, operation, *args, **kwargs):
        if operation == BUZZ:
            row = hand.id_reset_snapshot()['motor']['buzz_results']['BUS0 ID3']
            assert row == dict(running=True, high_count=1)
            hand.stop_motion()
            assert kwargs['cancelled']()
        return request(session, operation, *args, **kwargs)

    device.maintenance_request = Mock(side_effect=stop_during_buzz)
    result = finish(hand, hand.request_motor_buzz(0, 3))
    hand.stop.assert_called_once()
    assert result['status'] == 'FAILED'
    assert [call.args[1] for call in device.maintenance_request.call_args_list] == [BEGIN, BUZZ, END]
    row = hand.id_reset_snapshot()['motor']['buzz_results']['BUS0 ID3']
    assert 'interrupted' in row['error'] and row['high_count'] == 1
    assert 'verdict' not in row and 'outbound_load' not in row and 'running' not in row


@pytest.mark.parametrize('replace_comm', [False, True])
def test_motor_buzz_discards_late_reply_after_disconnect(hand, renumber_device, monkeypatch, replace_comm):
    device, _ = renumber_device
    finish(hand, hand.request_id_scan())
    request = device.maintenance_request

    def disconnect_on_reply(session, operation, *args, **kwargs):
        result = request(session, operation, *args, **kwargs)
        if operation == BUZZ:
            if replace_comm:
                hand._controller.comm = MotorDevice()
            else:
                monkeypatch.setattr(hand, 'is_comm_connected', lambda: False)
        return result

    device.maintenance_request = Mock(side_effect=disconnect_on_reply)
    result = finish(hand, hand.request_motor_buzz(0, 3))
    assert result['status'] == 'FAILED' and 'Normal' not in result['message']
    assert [call.args[1] for call in device.maintenance_request.call_args_list] == [BEGIN, BUZZ, END]
    assert not hand.id_reset_snapshot()['motor']['buzz_results']


def test_motor_buzz_rescan_and_disconnect_discard_results(hand, renumber_device, monkeypatch):
    device, _ = renumber_device
    for _ in range(2):
        device.trip_loads = [(200, 0)]
        finish(hand, hand.request_id_scan())
        assert not hand.id_reset_snapshot()['motor']['buzz_results']
        finish(hand, hand.request_motor_buzz(0, 3))
        assert hand.id_reset_snapshot()['motor']['buzz_results']['BUS0 ID3']['high_count'] == 1
    monkeypatch.setattr(hand, 'is_comm_connected', lambda: False)
    assert not hand.id_reset_snapshot()['motor']['buzz_results']
    monkeypatch.setattr(hand, 'is_comm_connected', lambda: True)
    assert not hand.request_motor_buzz(0, 3).accepted
