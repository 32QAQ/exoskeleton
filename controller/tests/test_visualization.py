import copy
import json
import threading
import urllib.request
import urllib.error
import xml.etree.ElementTree as ET
from pathlib import Path
import pytest
import server as app
from visualization import Visualization, defaults, validate


def test_mapping_is_four_joints_per_arm_without_5_or_10():
    config = defaults()
    assert [r['motor_id'] for r in config['joints'].values()] == [1, 2, 3, 4, 6, 7, 8, 9]
    assert all(r['zero_motor_deg'] is None for r in config['joints'].values())


@pytest.mark.parametrize('field,value', [('ratio', 0), ('ratio', float('nan')), ('direction', 0), ('port', -1), ('motor_id', 127), ('offset_deg', float('inf'))])
def test_reject_invalid_display_mapping(field, value):
    config = defaults(); config['joints']['left_elbow'][field] = value
    with pytest.raises(ValueError): validate(config)


def test_unique_motor_mapping_and_restart(tmp_path):
    service = Visualization(tmp_path / 'visualization.json'); config = defaults()
    config['joints']['left_elbow']['direction'] = -1
    service.save(config)
    assert Visualization(service.path).config['joints']['left_elbow']['direction'] == -1
    config['joints']['right_elbow']['motor_id'] = 3
    with pytest.raises(ValueError, match='重复'): service.save(config)
    assert service.config['joints']['right_elbow']['motor_id'] == 8


def test_capture_only_fresh_stationary_physical_axes_and_clear_when_remapping(tmp_path):
    service = Visualization(tmp_path / 'visualization.json')
    state = dict(connected=True, demo=False, buses={'0':dict(fault=0, tx_errors=0, rx_errors=0)},
        nodes=[dict(port=0, id=3, model='4530_0', firmware='0.6.5', online=True, age_ms=10, fault=0, position_deg=36., velocity_rpm=0),
               dict(port=0, id=4, model='3532_0', firmware='0.6.6', online=True, age_ms=700, fault=0, position_deg=90., velocity_rpm=0)])
    result = service.capture(state, ['left_elbow', 'left_wrist'])
    assert result['captured'] == ['left_elbow'] and result['skipped'] == ['left_wrist']
    assert service.config['joints']['left_elbow']['zero_motor_deg'] == 36
    assert not result['actuation_enabled']
    state['demo'] = True
    with pytest.raises(ValueError): service.capture(state, ['left_elbow'])
    config = copy.deepcopy(service.config)
    config['joints']['left_elbow']['motor_id'] = 11
    service.save(config)
    assert service.config['joints']['left_elbow']['zero_motor_deg'] is None


def test_urdf_meshes_resolve_and_single_dual_left_chain_identical():
    root = Path(app.ROOT) / 'static' / 'robot'
    robots = [ET.parse(root / name).getroot() for name in ('single_arm_180.urdf', 'dual_arm_180.urdf')]
    for robot, count in zip(robots, (15, 30)):
        meshes = robot.findall('.//visual/geometry/mesh'); assert len(meshes) == count
        for mesh in meshes: assert (root / mesh.attrib['filename']).is_file()
    a = {j.attrib['name']:(j.attrib, [(e.tag, e.attrib) for e in j]) for j in robots[0].findall('joint')}
    b = {j.attrib['name']:(j.attrib, [(e.tag, e.attrib) for e in j]) for j in robots[1].findall('joint')}
    assert all(a[k] == b[k] for k in a)


def test_assets_routes_and_display_actions_cannot_call_motor_rpc(tmp_path, monkeypatch):
    console = app.Console(); console.visualization = Visualization(tmp_path / 'v.json')
    monkeypatch.setattr(app, 'CONSOLE', console)
    def forbidden(*args): raise AssertionError('Display mapping must not call motor RPC')
    monkeypatch.setattr(console, 'rpc', forbidden)
    console.action(dict(op='visualization_save', config=defaults()))
    http = app.ThreadingHTTPServer(('127.0.0.1', 0), app.Handler)
    thread = threading.Thread(target=http.serve_forever, daemon=True); thread.start()
    base = 'http://127.0.0.1:%d' % http.server_port
    try:
        for path in ['/robot/', '/robot/viewer.mjs', '/robot/vendor/three.core.js', '/robot/single_arm_180.urdf', '/robot/meshes_m/left_hand_motor.stl', '/api/visualization']:
            with urllib.request.urlopen(base+path) as r:
                assert r.status == 200 and len(r.read()) > 100
                if path.endswith('.mjs'): assert 'javascript' in r.headers['Content-Type']
        for path in ['/robot/../../server.py', '/robot/%2e%2e/%2e%2e/server.py', '/robot/%5c..%5c..%5cserver.py']:
            with pytest.raises(urllib.error.HTTPError): urllib.request.urlopen(base+path)
    finally:
        console.running = False; http.shutdown(); http.server_close(); thread.join()
