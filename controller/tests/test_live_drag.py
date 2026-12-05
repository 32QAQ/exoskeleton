import copy
import json
from pathlib import Path
import pytest
from agent import MotorService
from free_drag import DragController
from drag_presets import PRESETS, preset_for, follow_targets
from visualization import defaults
from test_free_drag import Clock, FeedbackBridge, OWNER, hand_start


class MultiBridge(FeedbackBridge):
    def query(self, ident, data, wait=.015):
        self.feedback['id'] = ident
        return super().query(ident, data, wait)


@pytest.fixture
def rig():
    clock=Clock();service=MotorService(MultiBridge)
    for preset in PRESETS.values():
        for ident in preset['ids']:
            service.nodes[(0,ident)]=dict(port=0,id=ident,model=preset['model']['model_name'],
                firmware=preset['model']['firmware'],last_seen=clock(),responses=0)
    service.drag=DragController(service,clock=clock)
    return service,clock


def test_reports_are_paired_without_changing_the_tuned_model():
    for joint,preset in PRESETS.items():
        model=preset['model']
        assert model['breakaway_duration_ms']==100
        assert model['direction_source']=='encoder' and model['gravity'] is False
        a,b=preset['ids'];node=dict(model=model['model_name'],firmware=model['firmware'])
        assert preset_for((0,a),node,'left_'+joint)==preset_for((0,b),node,'right_'+joint)==model
        assert preset_for((0,12),node) is None
        assert preset_for((1,a),node) is None
        assert preset_for((0,a),dict(node,model='other')) is None
        assert preset_for((0,a),dict(node,firmware='0.6.6')) == model


def test_online_right_targets_ignore_left_and_extra_ids(rig):
    service,clock=rig
    nodes=[dict(n,online=True) for k,n in service.nodes.items() if k[1]>=6]
    nodes.append(dict(nodes[0],id=12))
    state=dict(nodes=nodes,connected=True,demo=False,allow_control=True)
    assert [t['id'] for t in follow_targets(state,defaults(),'both')]==[6,7,8,9]
    assert follow_targets(state,defaults(),'left')==[]
    config=defaults();config['joints']['right_shoulder_1']['motor_id']=12
    with pytest.raises(ValueError,match='不匹配'):follow_targets(state,config,'right')
    with pytest.raises(ValueError):follow_targets(dict(state,demo=True),defaults(),'right')


def test_eight_axes_continue_on_lease_stop_individually_and_never_restart(rig):
    service,clock=rig
    targets=[dict(port=p,id=i) for p,i in service.nodes]
    service.drag.start_follow(dict(owner=OWNER,targets=targets))
    bridge=service.bridge(0)
    assert not bridge.motion_writes  # all preflight before actuation
    for _ in range(710):
        clock.step();service.drag.heartbeat(OWNER);service.drag.tick()
    assert len(service.drag.active)==8
    assert {i for i,data in bridge.motion_writes}=={1,2,3,4,6,7,8,9}
    assert all(c['deadline'] is None and len(c['samples'])==300 for c in service.drag.active.values())
    assert all(c['parameters']['breakaway_duration_ms']==100 for c in service.drag.snapshot()['active'])
    service.drag.halt(0,8);clock.step();service.drag.tick()
    assert len(service.drag.active)==7 and (0,8) not in service.drag.active
    clock.step(1.3);service.drag.heartbeat(OWNER)
    assert not service.drag.active


def test_failure_during_preflight_never_starts_any_axis(rig):
    service,clock=rig
    with pytest.raises(ValueError):
        service.drag.start_follow(dict(owner=OWNER,targets=[dict(port=0,id=6),dict(port=0,id=12)]))
    assert not service.drag.active and not service.bridge(0).motion_writes


def test_boost_duration_is_100ms_and_torque_sign_does_not_determine_direction(rig):
    service,clock=rig
    service.drag.start_follow(dict(owner=OWNER,targets=[dict(port=0,id=9)]))
    bridge=service.bridge(0);bridge.feedback['torque_nm']=-.1
    hand_start(service,clock,bridge);c=service.drag.active[(0,9)]
    assert c['boost_until']-clock()==pytest.approx(.1)
    for _ in range(3):clock.step();service.drag.tick()
    assert c['command']==pytest.approx(.2)
    clock.step(.026);service.drag.tick()
    assert c['command']==0  # no boost once 100ms elapsed; velocity below running deadband


def test_fixed_follow_does_not_use_saved_manual_experiments(rig):
    service,clock=rig
    service.drag.saved_tuning[service.drag.tuning_identity((0,6))]=dict(coulomb_nm=.8,breakaway_nm=1.)
    service.drag.start_follow(dict(owner=OWNER,targets=[dict(port=0,id=6)]))
    assert service.drag.active[(0,6)]['model']['fc_positive_nm']==.2


def test_eight_axes_have_time_for_queries_and_idle_node_polling(rig):
    service,clock=rig;bridge=service.bridge(0);query=bridge.query
    def timed(ident,data,wait=.015):
        clock.step(wait)
        return query(ident,data,wait)
    bridge.query=timed
    service.drag.start_follow(dict(owner=OWNER,targets=[dict(port=0,id=i) for p,i in service.nodes]))
    for _ in range(50):
        clock.step(.01+.015)  # agent select + one unrelated node poll
        service.drag.heartbeat(OWNER);service.drag.tick()
        assert len(service.drag.active)==8
    assert max(c['period_ms'] for c in service.drag.active.values())<100


def test_server_uses_saved_mapping_not_client_targets(rig,tmp_path,monkeypatch):
    import server
    from visualization import Visualization
    service,clock=rig
    console=server.Console();console.running=False
    console.visualization=Visualization(tmp_path/'display.json')
    console.state.update(connected=True,allow_control=True,demo=False,
        nodes=[dict(n,online=True,age_ms=0) for k,n in service.nodes.items() if k[1]>=6])
    calls=[]
    def rpc(req):
        calls.append(req)
        if req['op']=='drag_follow_start':return service.drag.start_follow(req)
        assert req['op']=='snapshot'
        return service.snapshot()
    monkeypatch.setattr(console,'rpc',rpc);monkeypatch.setattr(console,'event',lambda *a,**k:None)
    result=console.action(dict(op='visualization_drag_start',scope='right',owner=OWNER,targets=[dict(port=0,id=12)]))
    assert [t['id'] for t in result['targets']]==[6,7,8,9]
    assert set(service.drag.active)=={(0,i) for i in [6,7,8,9]}
