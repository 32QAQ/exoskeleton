import struct
import time
import pytest
from agent import MotorService
from protocol import motion_command, motor_payload
from simulator import FakeBridge

OWNER = 'test-browser-owner-1234'


@pytest.fixture
def service():
    s = MotorService(FakeBridge)
    s.bridge(1).motors[2] = dict(model='3532_0', offset=0)
    s.scan(1)
    s.scan(2)
    return s


def item(ident=1, port=1, **kw):
    return dict(dict(port=port, id=ident, mode='velocity', target=1,
                     duration=5, speed_limit=2, torque_limit=.8), **kw)


def start(s, *items, owner=OWNER):
    return s.motion.start(dict(owner=owner, ready=True, items=list(items)))


def test_official_motion_units_and_no_broadcast():
    speed, value = motion_command('velocity', 1, 2, 1.98)
    assert speed == bytes.fromhex('1e0e43002100')
    assert value == pytest.approx(1.005)
    position, value = motion_command('position', 90, 1.5, 3)
    assert position == b'\x20\x0e' + struct.pack('<hhh', 2500, 100, 50)
    torque, value = motion_command('torque', -.12)
    assert torque == bytes.fromhex('1b0ef4ff')
    for data in (speed, position, torque):
        with pytest.raises(ValueError, match='广播'):
            motor_payload(127, data)


@pytest.mark.parametrize('target', [float('nan'), float('inf'), True, '1', 11])
def test_invalid_targets_never_enable(service, target):
    with pytest.raises(ValueError):
        start(service, item(target=target))
    assert not service.motion.active
    assert not service.bridges[1].motion_writes


def test_batch_id_and_port_are_independent(service):
    start(service, item(1, target=1), item(2, mode='torque', target=.1), item(1, port=2, target=-1))
    service.motion.tick()
    assert set(service.motion.active) == {(1, 1), (1, 2), (2, 1)}
    assert service.bridges[1].motion_writes[0][0] == 1
    assert service.bridges[1].motion_writes[1][0] == 2
    assert service.bridges[2].motion_writes[0][1] != service.bridges[1].motion_writes[0][1]
    service.stop(1, 1)
    assert set(service.motion.active) == {(1, 2), (2, 1)}
    service.stop_all()
    assert not service.motion.active
    assert all(m['velocity'] == 0 for b in service.bridges.values() for m in b.motors.values())


def test_invalid_batch_does_not_start_valid_first_row(service):
    with pytest.raises(ValueError):
        start(service, item(), item(2, target=200))
    assert not service.motion.active
    assert not service.bridges[1].motion_writes


def test_duplicate_ids_and_unknown_ids_rejected(service):
    with pytest.raises(ValueError, match='重复'):
        start(service, item(), item())
    with pytest.raises(ValueError, match='不在线'):
        start(service, item(99))
    assert not service.motion.active


def test_no_ready_no_motion(service):
    with pytest.raises(ValueError, match='确认'):
        service.motion.start(dict(owner=OWNER, ready=False, items=[item()]))
    assert not service.motion.active


def test_duration_and_lease_are_controller_local(service):
    start(service, item(duration=.5))
    service.motion.tick()
    service.motion.active[(1, 1)]['deadline'] = time.monotonic() - 1
    service.motion.tick()
    assert not service.motion.active
    assert service.bridges[1].motors[1]['velocity'] == 0
    start(service, item())
    service.motion.tick()
    service.motion.lease_until = time.monotonic() - 1
    # A late owner heartbeat stops the old command instead of renewing it.
    service.motion.heartbeat(OWNER)
    assert not service.motion.active
    assert service.bridges[1].motors[1]['velocity'] == 0


def test_other_tab_cannot_renew_or_replace_owner(service):
    start(service, item())
    lease = service.motion.lease_until
    service.motion.heartbeat('other-browser-123456')
    assert service.motion.lease_until == lease
    with pytest.raises(ValueError, match='另一页面'):
        start(service, item(2), owner='other-browser-123456')
    assert set(service.motion.active) == {(1, 1)}


def test_monitoring_does_not_renew_motion(service):
    start(service, item())
    lease = service.motion.lease_until
    service.poll()
    service.snapshot()
    assert service.motion.lease_until == lease


def test_mode_change_scan_and_config_require_stopping(service):
    start(service, item())
    with pytest.raises(ValueError, match='切换'):
        start(service, item(mode='torque', target=.1))
    with pytest.raises(RuntimeError, match='先停止'):
        service.scan(1)
    with pytest.raises(RuntimeError, match='先停止'):
        service.configure('zero', 1, 1, True)


def test_bus_fault_stops_whole_port_without_later_motion_in_same_cycle(service):
    start(service, item(), item(2), item(1, port=2))
    service.bridges[1].bus['rx_errors'] = 1
    service.motion.tick()
    assert set(service.motion.active) == {(2, 1)}
    assert not service.bridges[1].motion_writes


def test_bus_fault_reported_by_first_reply_cancels_remaining_commands(service):
    start(service, item(), item(2))
    bridge = service.bridges[1]
    original = bridge.query
    def inject_fault(ident, data, wait=.015):
        replies = original(ident, data, wait)
        if data[0] == 0x1e:
            bridge.bus['rx_errors'] = 1
        return replies
    bridge.query = inject_fault
    service.motion.tick()
    assert not service.motion.active
    assert [i for i, _ in bridge.motion_writes] == [1]


def test_three_missing_replies_cancel_target(service):
    start(service, item())
    bridge = service.bridges[1]
    original = bridge.query
    def missing(ident, data, wait=.015):
        replies = original(ident, data, wait)
        return [] if data[0] == 0x1e else replies
    bridge.query = missing
    for _ in range(3):
        service.motion.tick()
    assert not service.motion.active
    assert bridge.motors[1]['velocity'] == 0


@pytest.mark.parametrize('field,value', [('fault', 1), ('velocity_rpm', 3), ('torque_nm', 1)])
def test_feedback_limits_stop_motor(service, field, value):
    start(service, item())
    bridge = service.bridges[1]
    original = bridge.query
    def over_limit(ident, data, wait=.015):
        replies = original(ident, data, wait)
        if data[0] == 0x1e:
            replies[0][field] = value
        return replies
    bridge.query = over_limit
    service.motion.tick()
    assert not service.motion.active


def test_stop_io_failure_does_not_leave_targets_scheduled(service):
    start(service, item())
    service.bridges[1].query = lambda *args: (_ for _ in ()).throw(OSError('unplugged'))
    service.motion.halt()
    assert not service.motion.active
    assert service.motion.events[-1]['level'] == 'error'


def test_close_stops_motion_before_releasing_bridge(service):
    start(service, item())
    service.motion.tick()
    service.close()
    assert not service.motion.active
    assert service.bridges[1].motors[1]['velocity'] == 0


def test_scheduler_stall_and_restart(service):
    start(service, item())
    service.motion.tick()
    service.motion.last_cycle -= .6
    service.motion.tick()
    assert not service.motion.active
    start(service, item())
    service.motion.tick()
    assert service.motion.active


@pytest.mark.parametrize('mode', ['velocity', 'position', 'torque', 'impedance'])
def test_cumulative_travel_does_not_stop_any_mode_but_duration_still_does(service, mode):
    # Include an old client's cap: legacy fields must not restore the limit.
    start(service, item(mode=mode, target=0, kp=0, kd=0, travel_limit=.1))
    bridge = service.bridges[1]
    original = bridge.query
    position = [0]
    def feedback(ident, data, wait=.015):
        replies = original(ident, data, wait)
        for reply in replies:
            if reply.get('state'):
                reply.update(position_deg=position[0], velocity_rpm=0, torque_nm=0)
        return replies
    bridge.query = feedback
    for angle in (0, 300, 0, 300, 0):
        position[0] = angle
        service.motion.tick()
        assert (1, 1) in service.motion.active
    assert service.motion.active[(1, 1)]['travel'] >= 1200
    assert 'travel_limit' not in service.motion.snapshot()['active'][0]
    service.motion.active[(1, 1)]['deadline'] = time.monotonic() - 1
    service.motion.tick()
    assert not service.motion.active
    record = service.motion.recent_runs[-1]
    assert record['travel'] >= 1200 and '时长结束' in record['reason']
    assert 'travel_limit' not in record


@pytest.mark.parametrize('mode', ['position', 'impedance'])
def test_targets_beyond_old_travel_limit_pass_preflight(service, mode):
    start(service, item(mode=mode, target=900, position_reference='absolute', kp=0, kd=0))
    assert service.motion.active[(1, 1)]['target'] == pytest.approx(900, abs=.036)


def test_position_rollover_keeps_distance_statistics_without_stopping(service):
    start(service, item(target=0))
    cmd = service.motion.active[(1, 1)]
    cmd.update(last_position=1179, travel=1000)
    bridge = service.bridges[1]
    original = bridge.query
    def wrapped(ident, data, wait=.015):
        replies = original(ident, data, wait)
        for reply in replies:
            if reply.get('state'):
                reply.update(position_deg=-1179, velocity_rpm=0, torque_nm=0)
        return replies
    bridge.query = wrapped
    service.motion.tick()
    assert service.motion.active[(1, 1)]['travel'] == pytest.approx(1001.296)
