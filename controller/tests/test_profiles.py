import struct
import pytest
from agent import MotorService
from protocol import motion_command, motor_payload
from simulator import FakeBridge
from motor_profiles import profile_for


def make_service():
    s = MotorService(FakeBridge)
    s.bridge(1).motors.update({2: dict(model='3532_0', offset=0), 3: dict(model='5036_0', offset=0)})
    s.scan(1)
    return s


def command(ident=1, **kw):
    return dict(dict(port=1, id=ident, mode='torque', target=.1, duration=.5), **kw)


def start(s, *items):
    return s.motion.start(dict(owner='profile-test-owner-12345', ready=True, items=list(items)))


def test_catalog_defaults_are_per_motor_and_not_client_profile():
    s = make_service()
    start(s, command(1), command(2), command(3, profile={'stall_torque_nm': 999}))
    actual = [(c['speed_limit'], c['torque_limit']) for c in s.motion.active.values()]
    assert actual == [(155, 13), (390, 3.9), (80, 28)]
    assert [n['profile']['rated_torque_nm'] for n in s.snapshot()['nodes']] == [2, .6, 6]


@pytest.mark.parametrize('ident,torque', [(1, 2), (2, .6), (3, 6)])
def test_rated_torque_is_allowed_but_above_rated_rejected(ident, torque):
    s = make_service()
    with pytest.raises(ValueError, match='额定'):
        start(s, command(ident, target=torque+.01))
    assert not s.bridges[1].motion_writes
    start(s, command(ident, target=-torque))
    s.motion.tick()
    payload = s.bridges[1].motion_writes[-1][1]
    motor_payload(ident, payload)  # The real bridge's whitelist must also allow it.
    assert struct.unpack('<h', payload[2:])[0] == round(-torque*100)


@pytest.mark.parametrize('field,value', [('speed_limit', 391), ('torque_limit', 4)])
def test_custom_limits_cannot_exceed_small_motor_catalog(field, value):
    s = make_service()
    kw = dict(limit_policy='custom', speed_limit=20, torque_limit=2)
    kw[field] = value
    with pytest.raises(ValueError, match='3532'):
        start(s, command(3), command(2, **kw))
    assert not s.motion.active and not s.bridges[1].motion_writes


@pytest.mark.parametrize('series,speed', [('3532', 390), ('4530', 155), ('5036', 80)])
def test_velocity_and_position_quantization_never_exceeds_catalog(series, speed):
    for sign in (-1, 1):
        data, effective = motion_command('velocity', sign*speed, speed)
        assert abs(effective) <= speed
        assert speed-abs(effective) < .015
        motor_payload(1, data)
    data, _ = motion_command('position', 0, speed)
    assert 0 < struct.unpack('<hhh', data[2:])[1]*.015 <= speed
    motor_payload(1, data)


@pytest.mark.parametrize('model', ['unknown', '5536_0', '3532_03', 'HTDW-3532-02-CNE'])
def test_unknown_or_unsupported_model_does_not_start(model):
    s = make_service()
    s.nodes[(1, 1)]['model'] = model
    assert profile_for(s.nodes[(1, 1)]) is None
    with pytest.raises(ValueError, match='型号手册'):
        start(s, command())
    assert not s.bridges[1].motion_writes


def test_speed_stop_records_actual_feedback_and_limits():
    s = make_service()
    start(s, command(3, limit_policy='custom', speed_limit=10, torque_limit=2))
    bridge = s.bridges[1]
    original = bridge.query
    def fast(ident, data, wait=.015):
        replies = original(ident, data, wait)
        if data[0] == 0x1b:
            replies[0].update(velocity_rpm=14.28, torque_nm=.52)
        return replies
    bridge.query = fast
    s.motion.tick()
    assert not s.motion.active
    run = s.motion.snapshot()['recent_runs'][-1]
    assert run['reason'] == '速度超限：14.280 rpm > 10.150 rpm'
    assert run['detail']['feedback']['fault'] == 0
    assert run['max_speed_rpm'] == 14.28 and run['max_torque_nm'] == .52
    assert run['speed_limit'] == 10 and run['profile_series'] == '5036'
    assert run['trace'][-1]['velocity_rpm'] == 14.28
    assert s.motion.events[-1]['detail'] == run['detail']


def test_catalog_request_does_not_inherit_stale_custom_fields():
    s = make_service()
    start(s, command(limit_policy='catalog', speed_limit=2, torque_limit=.8))
    assert s.motion.active[(1, 1)]['speed_limit'] == 155
