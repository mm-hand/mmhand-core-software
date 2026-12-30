"""Assembly ID transactions owned by HandBackend, never by the views.

职责：编排电机扫描和批量改号。
线程：应用操作工作线程。
输入：P4维护响应、用户编号和设备身份。
输出：逐步维护请求及只读进度。
状态所有权：拥有当前扫描结果。
禁止依赖：禁止直接访问UART或UI控件。
"""
from copy import deepcopy
from uuid import uuid4
from .id_protocol import (CAPABILITY, BEGIN, END, PROBE, RENAME, BUZZ,
                          TEMPORARY_MOTOR_ID, plan_motor_ids)
from .protocol import (SYSTEM_FAULT_CAN_OFFLINE, SYSTEM_FAULT_MULTITURN_UNKNOWN,
                       SYSTEM_FAULT_SERVO_OFFLINE,
                       SYSTEM_STATE_IDLE, SYSTEM_STATE_JOINT_BEYOND_WORKSPACE,
                       SYSTEM_STATE_READY, SYSTEM_STATE_UNCONTROLLABLE)
from .session_log import log_session

MOTOR_BUS_COUNT = 4
RESCAN = 'Scan (0–253) to check current motor IDs.'
BUZZ_DEGREES = 180
BUZZ_TIMEOUT_S = 15  # Two 6.5 s leg deadlines plus transport and torque checks.
BUZZ_HIGH_LOAD = 200
BUZZ_FAULT_COUNT = 3
# P4 status -> explanation; 0 never reaches this table.
BUZZ_ERRORS = {
    2: 'Controller refused the move; check for a latched STOP or an active control owner',
    3: 'P4 firmware does not support motor buzz diagnostics; upgrade P4 firmware',
    6: 'Maintenance session expired; retry',
    7: 'Communication, movement or return failed; check the bus, power and obstructions',
    8: 'Insufficient travel or samples; check clearance and retest unloaded',
    9: 'Load protection stopped motion; check for external load or obstruction before retesting',
}


class IdResetActions:
    def _init_id_reset(self):
        self._motor_scan = dict(rows=[], buzz_results={}, message='Connect P4 and scan all buses.',
                                generation=0, scanned=False)
        self._motor_scan_connection = None

    def _id_update(self, **fields):
        with self._application_lock:
            self._motor_scan.update(fields)

    def id_reset_snapshot(self, *, fresh=None, connection_generation=None):
        # Controller IO locks must be acquired before the application lock.
        if fresh is None:
            fresh = self._fresh_application_state()
        if connection_generation is None:
            connection_generation = self._controller.get_servo_abs_zero_generation_state()[-1]
        connected = fresh or self.is_comm_connected()
        with self._application_lock:
            if not connected or self._motor_scan_connection != (self.comm, connection_generation):
                self._motor_scan_connection = None
                if self._motor_scan['scanned'] or self._motor_scan['buzz_results']:
                    self._motor_scan.update(scanned=False, buzz_results={}, message='Connect P4 and scan all buses.')
            motor = deepcopy(self._motor_scan)
        motor['available'] = fresh
        return {'motor': motor}

    @staticmethod
    def _id_checked(result):
        if result['version'] != 3:
            raise ValueError('Unsupported ID maintenance protocol version')
        if result['status']:
            raise RuntimeError(f"Device rejected ID operation: status={result['status']}, stage={result['stage']}")
        return result

    def _id_begin(self, comm, session, cancelled):
        self._id_update(message='Entering maintenance…')
        try:
            self._id_checked(comm.maintenance_request(session, BEGIN, cancelled=cancelled))
        except Exception as exc:
            self._id_update(scanned=False, message=str(exc))
            try:
                comm.maintenance_request(session, END, timeout=1)
            except Exception:
                pass
            raise

    def request_id_scan(self, max_id=30):
        from .application_actions import OperationResult
        if type(max_id) is not int or max_id not in (30, TEMPORARY_MOTOR_ID):
            return OperationResult(False, None, 'Choose Scan (0–30) or Scan (0–253)')
        address_count = max_id + 1

        def scan(epoch):
            comm = self.comm
            connection_generation = self._controller.get_servo_abs_zero_generation_state()[-1]
            session = int(uuid4().hex[:8], 16) or 1
            cancelled = lambda: epoch != self._application_epoch or comm is not self.comm
            self._id_update(scanned=False, buzz_results={}, message='Checking maintenance support…')
            try:
                self._id_checked(comm.maintenance_request(0, CAPABILITY, cancelled=cancelled, timeout=2))
            except Exception as exc:
                self._id_update(message=f'Maintenance handshake failed: {exc}. Check the connection and firmware version.')
                raise
            self._id_begin(comm, session, cancelled)
            rows = []
            try:
                for bus in range(MOTOR_BUS_COUNT):
                    for identifier in range(address_count):
                        if cancelled():
                            raise InterruptedError('Scan cancelled')
                        reply = self._id_checked(comm.maintenance_request(session, PROBE, bus, identifier, cancelled=cancelled))
                        if reply['present']:
                            rows.append(dict(bus=bus, id=identifier))
                        checked = bus * address_count + identifier + 1
                        self._id_update(message=f'Scanning addresses {checked}/{MOTOR_BUS_COUNT * address_count}; found {len(rows)} servos')
            except Exception as exc:
                self._id_update(message=str(exc))
                raise
            finally:
                try:
                    self._id_checked(comm.maintenance_request(session, END, timeout=1))
                except Exception as exc:
                    self._id_update(message=f'Maintenance cleanup failed: {exc}; reconnect and scan again')
                    raise RuntimeError(f'Maintenance cleanup failed: {exc}') from exc
            message = f'Found {len(rows)} servos.'
            with self._application_lock:
                if cancelled():
                    return False, 'Scan cancelled'
                self._motor_scan_connection = (comm, connection_generation)
                self._motor_scan.update(rows=rows, scanned=True,
                                        generation=self._motor_scan['generation'] + 1, message=message)
            return True, message
        return self.submit_operation(f'Scan (0–{max_id})', scan)

    def request_motor_renumber(self, targets):
        from .application_actions import OperationResult
        state = self.id_reset_snapshot()['motor']
        if not state['available'] or not state['scanned']:
            return OperationResult(False, None, 'Connect P4 and scan all buses before renumbering')
        try:
            targets = dict(targets)
            planned = plan_motor_ids(state['rows'], targets)
        except (ValueError, TypeError, OverflowError) as exc:
            return OperationResult(False, None, str(exc))
        if not state['rows']:
            return OperationResult(False, None, 'No motors were found')

        def renumber(epoch):
            from .calibration_snapshot import invalidate_calibration_snapshot_scope
            from .motor_mapping import MOTOR_TO_JOINT_INDEX
            controller = self._controller
            comm = self.comm
            current_scan = self.id_reset_snapshot()['motor']
            if not current_scan['scanned'] or current_scan['generation'] != state['generation']:
                return False, f'The scan is no longer current. {RESCAN}'
            if not controller.servo_abs_zero_device_id(self.get_state_snapshot()):
                return False, 'P4 identity is unavailable; wait for device fingerprint'
            session = int(uuid4().hex[:8], 16) or 1
            cancelled = lambda: epoch != self._application_epoch or self.comm is not comm

            def present(bus, identifier):
                reply = comm.maintenance_request(session, PROBE, bus, identifier, cancelled=cancelled)
                return self._id_checked(reply)['present']

            self._id_update(buzz_results={})
            self._id_begin(comm, session, cancelled)
            failure = ''
            try:
                changed = {(bus, old) for (bus, old), new in targets.items() if old != new}
                for bus, old in sorted(changed):
                    if not present(bus, old):
                        raise ValueError(f'BUS{bus} ID{old} did not answer')
                # Final IDs are unique across buses. Temporary IDs are local to a bus.
                planned_destinations = {(bus, new) for bus, _, new in planned}
                final_ids = {new for _, new in planned_destinations if new != TEMPORARY_MOTOR_ID}
                checks = {(bus, new) for bus in range(MOTOR_BUS_COUNT) for new in final_ids}
                checks.update((bus, new) for bus, new in planned_destinations if new == TEMPORARY_MOTOR_ID)
                for bus, identifier in sorted(checks - targets.keys()):
                    if present(bus, identifier):
                        raise ValueError(f'Target ID {identifier} is occupied on BUS{bus}')

                affected = sum(1 << identifier for identifier in {i for _, old, new in planned for i in (old, new) if i < 27})
                joints = sum(1 << j for j in {MOTOR_TO_JOINT_INDEX[m] for m in range(27) if affected & (1 << m)})
                if affected:
                    invalidate_calibration_snapshot_scope(controller.calibration_snapshot_path, motor_mask=affected,
                                                          joint_mask=joints, reason='servo_id_reset')
                    controller._invalidate_coordinate_anchors(affected, 'servo_id_reset', self.get_state_snapshot())
                    with self._application_lock:
                        for joint in range(21):
                            if joints & (1 << joint):
                                self._motor_transactions[joint] = 'PENDING'
                for index, (bus, old, new) in enumerate(planned, 1):
                    step = f'BUS{bus} ID{old} → ID{new}'
                    self._id_update(message=f'Renumbering step {index}/{len(planned)}: {step}')
                    try:
                        if cancelled():
                            raise InterruptedError('Renumbering cancelled')
                        result = comm.maintenance_request(session, RENAME, bus, old, new, cancelled=cancelled)
                        self._id_checked(result)
                    except Exception as exc:
                        raise RuntimeError(f'{step}: {exc}') from exc

                verified = []
                missing = []
                for bus, identifier in sorted((bus, int(new)) for (bus, _), new in targets.items()):
                    if not present(bus, identifier):
                        if (bus, identifier) in planned_destinations:
                            raise ValueError(f'Post-renumber check failed: BUS{bus} ID{identifier} did not answer')
                        missing.append(f'BUS{bus} ID{identifier}')
                        continue
                    verified.append(dict(bus=bus, id=identifier))
                message = 'Motor IDs verified.'
                if missing:
                    message += f' Unchanged motors did not answer: {", ".join(missing)}.'
                self._id_update(rows=verified, generation=state['generation'] + 1,
                                message=f'{message} Repeat motor calibration after any ID change.', scanned=True)
                return True, message
            except Exception as exc:
                failure = f'{exc}. {RESCAN}'
                self._id_update(scanned=False, message=failure)
                return False, failure
            finally:
                try:
                    self._id_checked(comm.maintenance_request(session, END, timeout=1))
                    from .protocol import STATE_SYNC_ALL
                    self.request_state_sync(STATE_SYNC_ALL)
                except Exception as exc:
                    message = f'P4 maintenance cleanup failed: {exc}. Reconnect and scan current IDs.'
                    if failure:
                        message = f'{failure} {message}'
                    self._id_update(scanned=False, message=message)
                    raise RuntimeError(message) from exc
        return self.submit_operation('Renumber All', renumber)

    def _buzz_blocker(self):
        # Never RESET or release an owner for Buzz. During assembly other motors
        # may be absent or unreferenced; P4 still checks latches and the target.
        status = self.get_state_snapshot()
        if self._estop_requested_at:
            return 'Buzz refused: STOP is latched. Check the motor position before clearing STOP.'
        if status.system_fault_bitmap & ~(SYSTEM_FAULT_CAN_OFFLINE | SYSTEM_FAULT_SERVO_OFFLINE |
                                         SYSTEM_FAULT_MULTITURN_UNKNOWN):
            return 'Buzz refused: resolve the P4 fault before retesting.'
        if (status.control_enabled or status.servo_target_owner or status.system_state not in (
                SYSTEM_STATE_UNCONTROLLABLE, SYSTEM_STATE_IDLE, SYSTEM_STATE_READY,
                SYSTEM_STATE_JOINT_BEYOND_WORKSPACE)):
            return 'Buzz requires a stopped P4 with no active control owner.'
        if not self._fresh_application_state():
            return 'Buzz requires fresh P4 status.'
        return ''

    def request_motor_buzz(self, bus, identifier):
        """Run one measured round trip in one maintenance session unless interrupted."""
        from .application_actions import OperationResult
        state = self.id_reset_snapshot()['motor']
        if not state['available'] or not state['scanned']:
            return OperationResult(False, None, 'Connect P4 and scan all buses before buzzing a motor')
        bus, identifier = int(bus), int(identifier)
        if dict(bus=bus, id=identifier) not in state['rows']:
            return OperationResult(False, None, 'Scan all buses and select a motor to buzz')
        motor = f'BUS{bus} ID{identifier}'

        def buzz(epoch):
            blocked = self._buzz_blocker()
            if blocked:
                return False, blocked
            comm = self.comm
            current = self.id_reset_snapshot()['motor']
            if not current['scanned'] or current['generation'] != state['generation']:
                return False, f'The scan is no longer current. {RESCAN}'
            count = current['buzz_results'].get(motor, {}).get('high_count', 0)
            session = int(uuid4().hex[:8], 16) or 1

            def same_scan():
                return (comm is self.comm and self.is_comm_connected() and self._motor_scan['scanned']
                        and self._motor_scan['generation'] == state['generation'])

            def cancelled():
                return epoch != self._application_epoch or not same_scan()

            def publish(message, **fields):
                with self._application_lock:
                    if 'error' not in fields and cancelled():
                        raise InterruptedError('Buzz interrupted; check the motor position')
                    if same_scan():
                        self._motor_scan['buzz_results'][motor] = fields
                        self._motor_scan['message'] = message
                if not fields.get('running'):
                    log_session('BUZZ', message)

            self._id_begin(comm, session, cancelled)
            try:
                blocked = self._buzz_blocker()
                if blocked:
                    raise RuntimeError(blocked)
                publish(f'Buzzing {motor} · Trip 1/1…', running=True, high_count=count)
                result = comm.maintenance_request(
                    session, BUZZ, bus, identifier, BUZZ_DEGREES,
                    cancelled=cancelled, timeout=BUZZ_TIMEOUT_S)
                if result['version'] != 3:
                    raise ValueError('Unsupported ID maintenance protocol version')
                if result['status']:
                    raise RuntimeError(BUZZ_ERRORS.get(result['status'],
                                       f'P4 refused the move (status={result["status"]})'))
                outbound, returning = result.get('outbound_load'), result.get('return_load')
                if outbound is None or returning is None:
                    raise ValueError('Missing load measurements; upgrade P4 firmware')
                high = max(outbound, returning) >= BUZZ_HIGH_LOAD
                high_count = min(count + 1, BUZZ_FAULT_COUNT) if high else 0
                fault = high_count == BUZZ_FAULT_COUNT
                verdict = 'Normal'
                if fault:
                    verdict = 'FAULT — Replace motor'
                elif high:
                    verdict = f'High load {high_count}/{BUZZ_FAULT_COUNT} — Retest'
                message = f'Trip 1/1 · {motor}: outbound={outbound}, return={returning}; {verdict}'
                publish(message, outbound_load=outbound, return_load=returning, high_count=high_count,
                        verdict=verdict, fault=fault)
                return not fault, message
            except Exception as exc:
                message = f'{motor}: No result — {exc}'
                publish(message, error=str(exc), high_count=count)
                return False, message
            finally:
                try:
                    self._id_checked(comm.maintenance_request(session, END, timeout=1))
                except Exception as exc:
                    # STOP may invalidate the session before the in-flight trip replies.
                    if not cancelled():
                        self._id_update(scanned=False,
                                        message=f'Maintenance cleanup failed: {exc}; reconnect and scan again')
                        raise RuntimeError(f'Maintenance cleanup failed: {exc}') from exc
        return self.submit_operation('Buzz Motor', buzz)
