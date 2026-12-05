"""Rest/recoil regression: no physical CAN access."""
import json
from pathlib import Path
import pytest
from test_live_drag import rig
from test_free_drag import OWNER, hand_start, hand_steps


def begin(rig, ident=8):
    service,clock=rig
    service.drag.start_follow(dict(owner=OWNER,targets=[dict(port=0,id=ident)]))
    return service,clock,service.bridge(0),service.drag.active[(0,ident)]


def test_encoder_and_velocity_jitter_at_rest_cannot_start_compensation(rig):
    service,clock,bridge,c=begin(rig)
    for i in range(120):
        bridge.feedback.update(position_deg=[0,.036,0,-.036][i%4],velocity_rpm=[.03,.15,-.15,-.03][i%4])
        clock.step();service.drag.heartbeat(OWNER);service.drag.tick()
        assert c['command']==0 and c['motion_state']=='idle'
    assert not any(s['breakaway_active'] for s in c['samples'])


def test_one_count_then_velocity_noise_does_not_trigger_later(rig):
    service,clock,bridge,c=begin(rig)
    bridge.feedback.update(position_deg=.036,velocity_rpm=.12)
    clock.step();service.drag.tick()
    hand_steps(service,clock,bridge,0,12)
    for _ in range(10):
        bridge.feedback['velocity_rpm']=.3
        clock.step();service.drag.tick()
    assert c['command']==0 and c['boost_until']==0


@pytest.mark.parametrize('direction',[-1,1])
def test_rebound_has_no_opposite_torque_until_stable_then_fresh_intent(rig,direction):
    service,clock,bridge,c=begin(rig)
    hand_steps(service,clock,bridge,5*direction,8)
    assert c['command']==pytest.approx(.15*direction)
    hand_steps(service,clock,bridge,-5*direction,4)
    assert c['command']==0 and c['motion_state']=='settling'
    # Alternating rebound motion cannot keep adding energy in either direction.
    for v in [10,-10,6,-6,2,-2,.2,-.2]:
        hand_steps(service,clock,bridge,v,4)
        assert c['command']==0
    hand_steps(service,clock,bridge,0,8)
    assert c['motion_state']=='settling'
    hand_steps(service,clock,bridge,0,5)
    assert c['motion_state']=='idle' and c['command']==0
    hand_steps(service,clock,bridge,-5*direction,8)
    assert c['command']==pytest.approx(-.15*direction)


def test_position_drift_is_not_a_quiet_rearm_and_deadband_has_no_chatter(rig):
    service,clock,bridge,c=begin(rig)
    hand_steps(service,clock,bridge,5,6);hand_steps(service,clock,bridge,0,1)
    assert c['motion_state']=='settling'
    for _ in range(20):
        bridge.feedback['position_deg']+=.036
        bridge.feedback['velocity_rpm']=.1
        clock.step();service.drag.heartbeat(OWNER);service.drag.tick()
        assert c['command']==0 and c['motion_state']=='settling'


def test_deceleration_withdraws_torque_before_stop_and_no_restart_pulses(rig):
    service,clock,bridge,c=begin(rig)
    hand_steps(service,clock,bridge,10,8)
    assert c['command']==pytest.approx(.15)
    hand_steps(service,clock,bridge,1,1)
    assert 0<c['command']<.15
    hand_steps(service,clock,bridge,.1,1)
    assert c['command']==0 and c['boost_until']==0
    for _ in range(40):
        bridge.feedback['position_deg']+=.036 if _%2 else -.036
        bridge.feedback['velocity_rpm']=0
        clock.step();service.drag.heartbeat(OWNER);service.drag.tick()
        assert c['command']==0


def test_actual_id8_recoil_trace_never_reenters_opposite_assistance(rig):
    service,clock,bridge,c=begin(rig)
    rows=json.loads((Path(__file__).parent/'fixtures/id8-recoil.json').read_text())
    beginning=clock();c['previous_position']=rows[0][1]
    results=[]
    for t,pos,vel,old_command in rows:
        clock.now=beginning+t;bridge.feedback.update(position_deg=pos,velocity_rpm=vel)
        service.drag.heartbeat(OWNER);service.drag.tick()
        results.append(c['command'])
    assert max(results)>0
    assert all(command==0 for row,command in zip(rows,results) if row[0]>=.873)
    assert sum(abs(command) for command in results)<sum(abs(row[3]) for row in rows)*.15
