import copy
import json
import math
from pathlib import Path

import pytest
from arm_preparation import ArmPreparation, finite, validate_config

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def rig(tmp_path):
    config = json.loads((ROOT / 'config' / 'left_arm.json').read_text(encoding='utf-8'))
    path = tmp_path / 'arm.json'
    path.write_text(json.dumps(config), encoding='utf-8')
    arm = ArmPreparation(path, tmp_path / 'references')
    state = dict(connected=True, demo=True, motion={'active': []},
                 buses={'0': dict(fault=0, tx_errors=0, rx_errors=0)}, nodes=[])
    for joint in config['joints']:
        state['nodes'].append(dict(port=joint['port'], id=joint['motor_id'],
            model=joint['expected_series']+'_0', online=True, age_ms=10, fault=0,
            position_deg=30., velocity_rpm=0., torque_nm=0., responses=5))
    return arm, state, path


def calibrate(arm):
    # Synthetic independent transmission; NEVER production calibration values.
    for joint in arm.config['joints']:
        joint['axis'] = 'synthetic_test_axis'
        joint['calibration'] = dict(verified=True, transmission='independent', direction=-1,
            motor_deg_per_joint_deg=2., zero_motor_deg=10., min_deg=-90., max_deg=90.,
            max_velocity_deg_s=100., max_torque_nm=2., max_motor_torque_nm=.2)
    validate_config(arm.config)


def test_mapping_is_left_and_unknown_calibration_stays_unknown(rig):
    arm, state, _ = rig
    snapshot = arm.snapshot(state)
    assert snapshot['side'] == 'left' and snapshot['raw_ready']
    assert not snapshot['preview_ready'] and not snapshot['actuation_enabled']
    assert not snapshot['body_pose_available'] and not snapshot['game_feedback_ready']
    assert [j['region'] for j in snapshot['joints']] == ['shoulder', 'shoulder', 'elbow', 'wrist']
    assert [j['motor_id'] for j in snapshot['joints']] == [1, 2, 3, 4]
    assert all(j['position_deg'] is None and not j['valid'] for j in snapshot['joints'])
    with pytest.raises(ValueError, match='待确认'):
        arm.preview(state, {'joints': [dict(key='left_elbow', target_deg=0)]})


@pytest.mark.parametrize('field,value', [('age_ms', 201), ('age_ms', -1), ('age_ms', True),
    ('online', False), ('fault', 1), ('fault', False), ('model', '3532_0'),
    ('position_deg', float('nan')), ('velocity_rpm', float('inf')), ('torque_nm', True)])
def test_invalid_feedback_never_becomes_joint_state(rig, field, value):
    arm, state, _ = rig
    calibrate(arm)
    state['nodes'][0][field] = value
    snap = arm.snapshot(state)
    assert not snap['raw_ready'] and not snap['preview_ready']
    assert not snap['joints'][0]['raw_valid']
    assert snap['joints'][0]['position_deg'] is None
    json.dumps(snap, allow_nan=False)


@pytest.mark.parametrize('mutation', ['disconnect', 'missing', 'duplicate', 'bus_error', 'bus_missing', 'bus_unknown'])
def test_connection_and_bus_conditions_block(rig, mutation):
    arm, state, _ = rig
    calibrate(arm)
    if mutation == 'disconnect': state['connected'] = False
    if mutation == 'missing': state['nodes'].pop(0)
    if mutation == 'duplicate': state['nodes'].append(copy.deepcopy(state['nodes'][0]))
    if mutation == 'bus_error': state['buses']['0']['rx_errors'] = 1
    if mutation == 'bus_missing': state['buses'] = {}
    if mutation == 'bus_unknown': state['buses']['0']['fault'] = None
    assert not arm.snapshot(state)['raw_ready']
    with pytest.raises(ValueError): arm.capture_reference(state)


def test_conversion_pd_units_and_motor_limit(rig):
    arm, state, _ = rig
    calibrate(arm)
    state['nodes'][0]['velocity_rpm'] = 1.
    snap = arm.snapshot(state)
    assert snap['preview_ready']
    assert snap['joints'][0]['position_deg'] == -10.
    assert snap['joints'][0]['velocity_deg_s'] == -3.
    request = {'joints': [dict(key='left_shoulder_1', target_deg=0, kp=1, kd=.1)]}
    result = arm.preview(state, request)
    expected = math.radians(10) + .1*math.radians(3)
    assert result['joints'][0]['joint_torque_nm'] == pytest.approx(expected)
    assert result['joints'][0]['estimated_motor_torque_nm'] == pytest.approx(-expected/2)
    assert not result['sent'] and not result['actuation_enabled']
    request['joints'][0]['kp'] = 20
    limited = arm.preview(state, request)['joints'][0]
    assert limited['limited'] and limited['joint_torque_nm'] == .4
    assert limited['estimated_motor_torque_nm'] == -.2


def test_catalog_and_joint_caps(rig):
    arm, state, _ = rig
    calibrate(arm)
    c = arm.config['joints'][3]['calibration']
    c.update(max_motor_torque_nm=100, max_torque_nm=100)
    req = {'joints': [dict(key='left_wrist_1', target_deg=90, kp=20)]}
    assert arm.preview(state, req)['joints'][0]['joint_torque_nm'] == 1.2
    c['max_torque_nm'] = .1
    assert arm.preview(state, req)['joints'][0]['joint_torque_nm'] == .1


@pytest.mark.parametrize('field,value', [('position_deg', 300), ('velocity_rpm', 40), ('torque_nm', .21)])
def test_calibrated_envelope_blocks_preview(rig, field, value):
    arm, state, _ = rig
    calibrate(arm)
    state['nodes'][0][field] = value
    assert not arm.snapshot(state)['preview_ready']
    with pytest.raises(ValueError):
        arm.preview(state, {'joints': [dict(key='left_shoulder_1', target_deg=0)]})


def test_reference_is_candidate_only_and_never_changes_calibration(rig):
    arm, state, path = rig
    before = path.read_bytes(), copy.deepcopy(arm.config)
    one = arm.capture_reference(state)
    two = arm.capture_reference(state)
    assert one['file'] != two['file']
    record = json.loads((arm.records_dir / one['file']).read_text(encoding='utf-8'))
    assert not record['verified'] and record['snapshot']['source'] == 'simulation'
    assert (path.read_bytes(), arm.config) == before
    state['nodes'][0]['velocity_rpm'] = .16
    with pytest.raises(ValueError, match='移动'): arm.capture_reference(state)
    state['nodes'][0]['velocity_rpm'] = 0
    state['motion']['active'] = [{'port': 0, 'id': 1}]
    with pytest.raises(ValueError): arm.capture_reference(state)
    calibrate(arm)
    with pytest.raises(ValueError, match='停止'):
        arm.preview(state, {'joints': [dict(key='left_shoulder_1', target_deg=0)]})


@pytest.mark.parametrize('items', [[], [dict(key='unknown', target_deg=0)],
    [dict(key='left_elbow', target_deg=0)]*2, [dict(key='left_elbow', target_deg=True)],
    [dict(key='left_elbow', target_deg=91)], [dict(key='left_elbow', target_deg=0, kp=-1)],
    [dict(key='left_elbow', target_deg=0, feedforward_nm=3)]])
def test_invalid_targets_rejected(rig, items):
    arm, state, _ = rig
    calibrate(arm)
    with pytest.raises(ValueError): arm.preview(state, {'joints': items})


def test_invalid_config_fails_closed(rig):
    arm, state, path = rig
    config = copy.deepcopy(arm.config)
    config['joints'][1]['motor_id'] = 1
    with pytest.raises(ValueError, match='重复'): validate_config(config)
    config = copy.deepcopy(arm.config)
    config['joints'][0]['calibration']['verified'] = True
    with pytest.raises(ValueError, match='缺少'): validate_config(config)
    path.write_text('{broken', encoding='utf-8')
    broken = ArmPreparation(path, arm.records_dir)
    snapshot = broken.snapshot(state)
    assert snapshot['config_error'] and not snapshot['preview_ready'] and not snapshot['raw_ready']
    with pytest.raises(ValueError): broken.capture_reference(state)


def test_extreme_inputs_are_finite_or_rejected(rig):
    assert not finite(10**400)
    arm, state, _ = rig
    calibrate(arm)
    c = arm.config['joints'][0]['calibration']
    c.update(min_deg=-1e308, max_deg=1e308, motor_deg_per_joint_deg=1)
    state['nodes'][0]['position_deg'] = -1e308
    with pytest.raises(ValueError, match='计算力矩无效'):
        arm.preview(state, {'joints': [dict(key='left_shoulder_1', target_deg=-1e308, kp=20)]})


def test_preparation_actions_do_not_call_control_rpc(rig, monkeypatch):
    import server
    arm, state, _ = rig
    calibrate(arm)
    # Avoid starting a worker; exercise the real action routing with a controlled snapshot.
    console = object.__new__(server.Console)
    import threading
    console.lock = threading.RLock()
    console.arm, console.state = arm, state
    console.snapshot = lambda: copy.deepcopy(state)
    calls = []
    console.rpc = lambda request: calls.append(request) or state
    console.accept_snapshot = lambda value: None
    console.event = lambda *args: None
    console.action({'op': 'joint_preview', 'joints': [dict(key='left_elbow', target_deg=0, kp=1)]})
    assert calls == []
    console.action({'op': 'capture_joint_reference'})
    assert calls == [{'op': 'poll'}]


def test_joint_log_preserves_history_and_replay_has_no_output_to_motors(rig, tmp_path, capsys):
    from tools import joint_log
    arm, state, _ = rig
    snapshot = arm.snapshot(state)
    path = tmp_path / 'recording.jsonl'
    entry = dict(v=1, type='joint_log_sample', elapsed_s=0, snapshot=snapshot)
    path.write_text(json.dumps(entry)+'\n', encoding='utf-8')
    result = joint_log.summary(path)
    assert result['samples'] == 1 and result['raw_ready_samples'] == 1
    assert not result['sent'] and result['sources'] == ['simulation']
    joint_log.replay(path)
    output = json.loads(capsys.readouterr().out)
    assert output['replay_only'] and not output['sent']
    assert output['recorded']['snapshot'] == snapshot
    with pytest.raises(FileExistsError): joint_log.record('http://127.0.0.1:18767', path)
    with pytest.raises(ValueError): joint_log.endpoint('http://remote.example:18765')
