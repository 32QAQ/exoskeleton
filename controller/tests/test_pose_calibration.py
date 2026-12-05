import copy
import json
from pathlib import Path
import pytest
from agent import MotorService
from simulator import FakeBridge
from visualization import Visualization, ARMS_DOWN, JOINTS
import server as app


@pytest.fixture
def motors():
    def factory(port):
        bridge = FakeBridge(port)
        bridge.motors = {i:dict(model='4530_0', offset=0) for i in range(1, 11)}
        return bridge
    service = MotorService(factory); service.scan(0)
    yield service
    service.close()


def targets(ids):
    return [dict(port=0, id=i) for i in ids]


def state(service):
    return dict(service.poll(), connected=True, demo=False, allow_control=True)


def request(scope='left'):
    return dict(op='visualization_calibrate_zero', pose='arms_down', scope=scope, confirmed=True)


def test_batch_zero_is_addressed_and_leaves_excluded_motors_untouched(motors):
    bridge = motors.bridges[0]; calls=[]; original=bridge.query
    def record(ident, data, wait=.015):
        if data[:2] == b'\x03\x03': calls.append((ident,data))
        return original(ident,data,wait)
    bridge.query=record
    result=motors.calibrate_zero(targets([1,2,3,4,6,7,8,9]))
    assert result['complete']
    assert [ident for ident,data in calls if data==b'\x03\x03\x03'] == [1,2,3,4,6,7,8,9]
    assert all(r['zero_verified'] and r['save_verified'] for r in result['results'])
    assert bridge.motors[5]['offset']==bridge.motors[10]['offset']==0
    assert not bridge.motion_writes


def test_preflight_last_motor_moving_writes_nothing(motors):
    motors.bridges[0].motors[4]['velocity']=1
    result=motors.calibrate_zero(targets([1,2,3,4]))
    assert '未静止' in result['preflight_error']
    assert all(r['status']=='not_started' for r in result['results'])
    assert not motors.bridges[0].writes


def test_save_failure_reports_zeroed_and_stops_before_next_axis(motors):
    bridge=motors.bridges[0]; original=bridge.query
    bridge.query=lambda ident,data,wait=.015: [] if data==b'\x03\x03\x02' else original(ident,data,wait)
    result=motors.calibrate_zero(targets([3,4]))
    first,second=result['results']
    assert not result['complete'] and first['zero_verified'] and not first['save_verified']
    assert second['status']=='not_started' and bridge.motors[4]['offset']==0
    assert bridge.writes == [b'\x03\x03\x03']


def test_zero_without_ack_reports_unknown_and_never_saves(motors):
    bridge=motors.bridges[0]; original=bridge.query
    def missing_ack(ident,data,wait=.015):
        result=original(ident,data,wait)
        return [] if data==b'\x03\x03\x03' else result
    bridge.query=missing_ack
    result=motors.calibrate_zero(targets([3,4]))
    assert result['results'][0]['status']=='uncertain'
    assert not result['results'][0]['zero_verified']
    assert result['results'][1]['status']=='not_started'
    assert bridge.writes==[b'\x03\x03\x03']


@pytest.mark.parametrize('ids', [[3,3],[3,11],[127],[]])
def test_invalid_targets_never_write(motors, ids):
    with pytest.raises(ValueError): motors.calibrate_zero(targets(ids))
    assert not motors.bridges[0].writes


def test_console_calibration_persists_pose_and_actual_zero_and_preserves_other_arm(tmp_path, motors, monkeypatch):
    console=app.Console();console.running=False
    monkeypatch.setattr(console, 'event', lambda *args, **kwargs: None)
    console.visualization=Visualization(tmp_path/'display.json')
    original=copy.deepcopy(console.visualization.config)
    console.state.update(state(motors))
    def rpc(req):
        if req['op']=='calibrate_zero':return motors.calibrate_zero(req['targets'])
        assert req['op']=='poll';return motors.poll()
    monkeypatch.setattr(console,'rpc',rpc)
    result=console.action(request())
    assert result['complete']
    reloaded=Visualization(console.visualization.path)
    for name in JOINTS:
        row=reloaded.config['joints'][name]
        if name.startswith('left_'):
            assert row['zero_motor_deg']==0
            assert row['offset_deg']==ARMS_DOWN[name.split('_',1)[1]]
            assert row['reference_pose']=='arms_down' and row['reference_status']=='verified'
        else: assert row==original['joints'][name]
    assert reloaded.last_calibration['complete']
    assert reloaded.snapshot()['revision']==console.snapshot()['visualization_revision']


@pytest.mark.parametrize('change', ['unconfirmed','offline','demo','readonly','missing_axis','moving','active'])
def test_calibration_rejects_ineligible_state_before_config_or_rpc(tmp_path, motors, monkeypatch, change):
    console=app.Console();console.running=False
    console.visualization=Visualization(tmp_path/'display.json');console.state.update(state(motors))
    req=request()
    if change=='unconfirmed':req['confirmed']=False
    if change=='offline':console.state['connected']=False
    if change=='demo':console.state['demo']=True
    if change=='readonly':console.state['allow_control']=False
    if change=='missing_axis':console.state['nodes']=[n for n in console.state['nodes'] if n['id']!=4]
    if change=='moving':console.state['nodes'][0]['velocity_rpm']=1
    if change=='active':console.state['free_drag']['active']=[dict(id=1)]
    monkeypatch.setattr(console,'rpc',lambda _:pytest.fail('Must not call motor RPC'))
    with pytest.raises(ValueError):console.action(req)
    assert not console.visualization.path.exists()


def test_partial_results_update_only_confirmed_zero_and_retain_unattempted_reference(tmp_path, motors):
    display=Visualization(tmp_path/'display.json');cfg=copy.deepcopy(display.config)
    cfg['joints']['left_elbow'].update(direction=-1,ratio=2,zero_motor_deg=45)
    cfg['joints']['left_wrist'].update(zero_motor_deg=123)
    display.persist(cfg)
    plan=display.calibration_plan(state(motors),request())
    before=display.begin_calibration(plan,'left')
    result=dict(complete=False,results=[
        dict(port=0,id=1,status='saved',zero_verified=True,save_verified=True,after_deg=.036),
        dict(port=0,id=2,status='uncertain',zero_verified=False,save_verified=False),
        dict(port=0,id=3,status='not_started',zero_verified=False,save_verified=False),
        dict(port=0,id=4,status='not_started',zero_verified=False,save_verified=False)])
    display.finish_calibration(plan,before,result)
    assert display.config['joints']['left_shoulder_1']['zero_motor_deg']==.036
    assert display.config['joints']['left_shoulder_2']['reference_status']=='uncertain'
    assert display.config['joints']['left_elbow']==before['joints']['left_elbow']
    assert display.config['joints']['left_wrist']==before['joints']['left_wrist']


def test_interruption_does_not_reuse_old_zero_reference_after_restart(tmp_path, motors):
    display=Visualization(tmp_path/'display.json')
    plan=display.calibration_plan(state(motors),request())
    display.begin_calibration(plan,'left');display.calibration_failed('代理响应超时')
    reloaded=Visualization(display.path)
    assert all(reloaded.config['joints'][p['name']]['reference_status']=='uncertain' for p in plan)
    assert not reloaded.last_calibration['complete']


def test_pose_offset_matches_bundled_real_human_rig():
    rig=json.loads((Path(app.ROOT)/'static/robot/preview/human_dual_rig.json').read_text())
    assert ARMS_DOWN['elbow']==-rig['rest_elbow_deg']
