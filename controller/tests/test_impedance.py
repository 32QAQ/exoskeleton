import math
import struct
import time
import pytest
from agent import MotorService
from simulator import FakeBridge
from protocol import Bridge, motor_payload
from verification.native_mit_reference import impedance_command, impedance_payload


@pytest.fixture
def service():
    s = MotorService(FakeBridge)
    s.bridge(1).motors[2] = dict(model='3532_0', offset=0)
    s.scan(1)
    return s


def item(ident=1, **kw):
    return dict(dict(port=1,id=ident,mode='impedance',target=0,position_reference='relative',
                     kp=1,kd=.1,velocity_rpm=0,feedforward_nm=0,duration=1,
                     limit_policy='custom',speed_limit=10,torque_limit=1),**kw)


def start(s, *items):
    return s.motion.start(dict(owner='impedance-test-owner', ready=True, items=list(items)))


def test_official_bit_layout_midpoints_and_can_identifier():
    data, effective = impedance_command(0, 0, 0, 0, 0)
    # Position zero 0x8000; official signed offsets give V/T 0x7ff.
    # Positive-side gain midpoint avoids quantizing zero to negative feedback.
    assert data.hex() == '0080fff77f000880'
    assert impedance_payload(5,data) == struct.pack('<IBB',0x58005,12,8)+data
    assert effective['position_deg'] == pytest.approx(0)
    assert effective['velocity_rpm'] == pytest.approx(-600/4095)
    assert effective['feedforward_nm'] == pytest.approx(-100/4095)
    assert 0 < effective['kp'] < .032 and 0 < effective['kd'] < .008


def test_official_units_golden_vector():
    data, value = impedance_command(360, 60, 1, 10/math.tau, 2/math.tau)
    # Independent calculation with official physical ranges: p=42768,
    # v=2252, t=2067, kp=2073, kd=2067.
    assert data == bytes([0x10,0xa7,0xcc,0x38,0x81,0x19,0x38,0x81])
    assert value['position_deg'] == pytest.approx(360)
    assert value['kp'] == pytest.approx((2073*1600/4095-800)/math.tau)


@pytest.mark.parametrize('field,value', [('kp',-1),('kd',-1),('kp',128),('kd',32),('kp',True),('feedforward_nm',float('nan')),('target',float('inf')),('position_reference','guess')])
def test_invalid_batch_never_enables(service,field,value):
    with pytest.raises(ValueError):
        start(service,item(),item(2,**{field:value}))
    assert not service.motion.active and not service.bridges[1].motion_writes


def test_no_broadcast_or_negative_gains():
    data,_=impedance_command(0,0,0,1,.1)
    with pytest.raises(ValueError): impedance_payload(127,data)
    with pytest.raises(ValueError): impedance_payload(1,bytes(8))


def test_relative_reference_and_updates_keep_anchor(service):
    start(service,item(target=3))
    c = service.motion.active[(1,1)]
    anchor = c['anchor_position']
    assert c['target'] == pytest.approx(math.floor((anchor+3)/.036)*.036,abs=.036)
    service.bridges[1].motors[1]['position'] += 1
    start(service,item(target=4))
    updated=service.motion.active[(1,1)]
    assert updated['anchor_position']==anchor
    assert updated['target']==pytest.approx(anchor+4,abs=.036)
    with pytest.raises(ValueError,match='参考'):
        start(service,item(position_reference='absolute'))


def test_large_initial_spring_torque_rejected(service):
    with pytest.raises(ValueError,match='初始合成力矩'):
        start(service,item(2,target=15,kp=10))
    assert not service.bridges[1].motion_writes


def test_spring_damper_ff_equation_in_si_units():
    from motion import MotionController
    cmd={'impedance':dict(position_deg=90,velocity_rpm=30,feedforward_nm=.2,kp=2,kd=.1)}
    assert MotionController.impedance_torque(cmd,dict(position_deg=0,velocity_rpm=0)) == pytest.approx(math.pi+math.pi*.1+.2)


def test_runtime_output_clamps_and_heartbeat_stops(service):
    start(service,item(output_limit_nm=.1))
    service.bridges[1].motors[1]['position']-=10
    service.motion.tick()
    cmd=service.motion.active[(1,1)]
    assert cmd['limited'] and cmd['commanded_torque_nm']==.1
    assert service.bridges[1].motion_writes[-1][1] == bytes.fromhex('1b0e0a00')
    service.motion.lease_until=time.monotonic()-1
    service.motion.tick()
    assert not service.motion.active
    assert '心跳' in service.motion.recent_runs[-1]['reason']


def test_runtime_only_uses_verified_torque_protocol(service):
    start(service,item(target=3,kp=4))
    service.motion.tick()
    ident,data=service.bridges[1].motion_writes[-1]
    assert data[:2] == b'\x1b\x0e'
    assert struct.unpack_from('<I',motor_payload(ident,data))[0] == 0x18001
    assert not hasattr(Bridge,'query_impedance')


def test_missing_fresh_feedback_prevents_any_torque_write(service):
    start(service,item())
    bridge=service.bridges[1]
    original=bridge.query
    bridge.query=lambda ident,data,wait=.015: [] if data==b'\x00\x0e' else original(ident,data,wait)
    service.motion.tick()
    assert not service.motion.active and not bridge.motion_writes


def test_impedance_stall_threshold_is_100ms(service):
    start(service,item())
    service.motion.tick()
    service.motion.last_cycle-=.11
    service.motion.tick()
    assert not service.motion.active
    assert '100 ms' in service.motion.recent_runs[-1]['reason']


def test_feedback_wrap_boundary_rejected_before_motion(service):
    with pytest.raises(ValueError,match='目标位置'):
        start(service,item(target=1175,position_reference='absolute'))
    assert not service.bridges[1].motion_writes


def test_feedback_coordinate_boundary_still_stops_before_torque_write(service):
    start(service, item(kp=0, kd=0))
    bridge = service.bridges[1]
    original = bridge.query
    def near_boundary(ident, data, wait=.015):
        replies = original(ident, data, wait)
        if data == b'\x00\x0e':
            replies[0]['position_deg'] = 1175
        return replies
    bridge.query = near_boundary
    service.motion.tick()
    assert not service.motion.active and not bridge.motion_writes
    assert '位置量程' in service.motion.recent_runs[-1]['reason']


def test_output_limit_cannot_exceed_small_motor_rating(service):
    with pytest.raises(ValueError,match='输出限幅'):
        start(service,item(2,output_limit_nm=.61))


def test_more_than_four_active_rejected_when_impedance_present(service):
    b=service.bridges[1]
    for i in range(3,6):b.motors[i]=dict(model='5036_0',offset=0)
    service.scan(1)
    with pytest.raises(ValueError,match='4 台'):
        start(service,*[item(i) for i in range(1,6)])
    assert not b.motion_writes


def test_two_ids_keep_separate_impedance_targets(service):
    start(service,item(target=2),item(2,target=-1,kp=.4))
    service.motion.tick()
    assert len(service.motion.active)==2
    assert service.motion.active[(1,1)]['impedance']['kp'] != service.motion.active[(1,2)]['impedance']['kp']
    service.stop(1,1)
    assert set(service.motion.active)=={(1,2)}


def test_stop_one_id_services_other_impedance_with_realistic_io_time(service):
    now = [100.0]
    service.motion.clock = lambda: now[0]
    for node in service.nodes.values():
        node['last_seen'] = now[0]
    bridge = service.bridges[1]
    original = bridge.query

    def timed_query(ident, data, wait=.015):
        now[0] += wait
        return original(ident, data, wait)

    bridge.query = timed_query
    start(service, item(), item(2))
    service.motion.tick()
    count = service.motion.active[(1,2)]['sample_count']
    service.stop(1,1)
    service.motion.tick()
    assert set(service.motion.active) == {(1,2)}
    assert service.motion.active[(1,2)]['sample_count'] > count + 2
    assert not any('调度延迟' in e['text'] for e in service.motion.events)
