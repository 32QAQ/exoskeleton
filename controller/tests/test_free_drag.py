import copy
import math
import struct
import time
import pytest
from agent import MotorService
from free_drag import DragController, SPEEDS, identify, assist_torque, manual_profile
from simulator import FakeBridge

OWNER = 'free-drag-test-owner-1234'


def stages(fc_plus=.04, fc_minus=.05, b=.02):
    return [dict(steady=[dict(t=i*.04, velocity_rpm=v,
                torque_nm=math.copysign((fc_plus if v > 0 else fc_minus) + b*abs(v)*math.pi/30, v))
                for i in range(25)]) for v in SPEEDS]


def test_fit_recovers_asymmetric_coulomb_and_viscous_in_si_units():
    model = identify(stages())
    assert model['fc_positive_nm'] == pytest.approx(.04)
    assert model['fc_negative_nm'] == pytest.approx(.05)
    assert model['viscous_nm_s_rad'] == pytest.approx(.02)
    assert not model['gravity']


@pytest.mark.parametrize('failure', ['few', 'one_direction', 'zero_torque', 'wrong_sign', 'saturation', 'speed', 'noise'])
def test_bad_identification_cannot_produce_model(failure):
    data = stages()
    if failure == 'few': data[0]['steady'] = data[0]['steady'][:3]
    if failure == 'one_direction': data = data[:2]
    for i, row in enumerate(data[0]['steady']):
        if failure == 'zero_torque': row['torque_nm'] = 0
        if failure == 'wrong_sign': row['torque_nm'] = -.04
        if failure == 'saturation': row['torque_nm'] = .18
        if failure == 'speed': row['velocity_rpm'] = 4
        if failure == 'noise': row['torque_nm'] = .04 + (.04 if i%2 else -.04)
    with pytest.raises(ValueError): identify(data)


def test_compensation_rest_reversal_slew_cap_and_no_high_speed_extrapolation():
    model = identify(stages())
    assert assist_torque(model, 0, .05, .02) == 0
    assert assist_torque(model, -.5, .05, .02) == 0
    previous = 0
    for _ in range(30):
        current = assist_torque(model, 1.5, previous, .02)
        assert abs(current-previous) <= .0050001 and current <= .12
        previous = current
    assert previous == pytest.approx(.65*(.04 + .02*1.5*math.pi/30))
    assert assist_torque(model, 5, previous, .02) == pytest.approx(previous)
    for _ in range(30): previous = assist_torque(model, 30, previous, .02)
    assert previous == 0


class Clock:
    def __init__(self): self.now = time.monotonic()
    def __call__(self): return self.now
    def step(self, seconds=.025): self.now += seconds


class FeedbackBridge(FakeBridge):
    def __init__(self, port):
        super().__init__(port)
        self.calls = []
        self.feedback = dict(id=1, state=True, fault=0, position_deg=0, velocity_rpm=0, torque_nm=0)
        self.failure = None
    def query(self, ident, data, wait=.015):
        self.calls.append((ident, data))
        if self.failure == 'missing': return []
        if self.failure == 'bus': self.bus['tx_errors'] = 8
        if data in (b'\x00\x0e', b'\x01\x0e') or data[:2] in (b'\x1b\x0e', b'\x1e\x0e'):
            if data[:2] in (b'\x1b\x0e', b'\x1e\x0e'): self.motion_writes.append((ident, data))
            if self.failure == 'duplicate': return [dict(self.feedback)] * 2
            return [dict(self.feedback)]
        if data == b'\x00\x04': return [dict(id=1, firmware='0.6.6')]
        return super().query(ident, data, wait)


@pytest.fixture
def rig():
    service = MotorService(FeedbackBridge)
    service.scan(0)
    clock = Clock()
    service.drag = DragController(service, clock=clock)
    return service, clock, service.bridges[0]


def start(service, kind='calibrate', **kwargs):
    return service.drag.start(dict(port=0, id=1, kind=kind, ready=True, unloaded=True,
                                   owner=OWNER, duration=2, **kwargs))


def hand_steps(service, clock, bridge, velocity, count=1):
    """A hand actually moves the encoder, not just the velocity register."""
    bridge.feedback['velocity_rpm'] = velocity
    for _ in range(count):
        bridge.feedback['position_deg'] += velocity*6*.025
        clock.step(); service.drag.heartbeat(OWNER); service.drag.tick()


def hand_start(service, clock, bridge, direction=1):
    bridge.feedback['velocity_rpm'] = .1*direction
    bridge.feedback['position_deg'] += .036*direction
    clock.step(); service.drag.tick()
    bridge.feedback['position_deg'] += .072*direction
    clock.step(); service.drag.tick()


def test_no_calibration_no_assist_and_no_torque_without_ready(rig):
    service, clock, bridge = rig
    with pytest.raises(ValueError, match='辨识'): start(service, 'assist')
    req = dict(port=0, id=1, kind='calibrate', ready=False, unloaded=True, owner=OWNER)
    with pytest.raises(ValueError): service.drag.start(req)
    req.update(ready=True, unloaded=False)
    with pytest.raises(ValueError): service.drag.start(req)
    assert not bridge.motion_writes


@pytest.mark.parametrize('failure', ['fault', 'speed', 'torque', 'excursion', 'missing', 'duplicate', 'bus', 'nan', 'delay', 'lease'])
def test_pre_send_guards_cancel_and_stop_without_motion(rig, failure):
    service, clock, bridge = rig
    start(service)
    if failure == 'fault': bridge.feedback['fault'] = 1
    if failure == 'speed': bridge.feedback['velocity_rpm'] = 4.01
    if failure == 'torque': bridge.feedback['torque_nm'] = .31
    if failure == 'excursion': bridge.feedback['position_deg'] = 20.1
    if failure == 'nan': bridge.feedback['velocity_rpm'] = float('nan')
    if failure in ('missing', 'duplicate', 'bus'): bridge.failure = failure
    clock.step(1.3 if failure == 'lease' else .11 if failure == 'delay' else .025)
    service.drag.tick()
    assert not service.drag.active and not bridge.motion_writes
    assert bridge.calls[-1][1] == b'\x01\x0e'
    assert not service.drag.models


def test_late_heartbeat_cannot_resume_and_wrong_owner_cannot_renew(rig):
    service, clock, bridge = rig
    start(service)
    expiry = service.drag.lease_until
    clock.step(.5)
    service.drag.heartbeat('another-valid-owner')
    assert service.drag.lease_until == expiry
    clock.step(1)
    service.drag.heartbeat(OWNER)
    assert not service.drag.active


def test_mutual_exclusion_and_all_existing_stop_paths(rig):
    service, clock, bridge = rig
    start(service)
    with pytest.raises(ValueError, match='减阻'): service.motion.start({})
    with pytest.raises(RuntimeError): service.scan(0)
    with pytest.raises(RuntimeError): service.configure('zero', 0, 1, True)
    service.stop_all()
    assert not service.drag.active and not service.motion.active


def test_assist_quantization_progresses_and_never_has_position_target(rig):
    service, clock, bridge = rig
    service.drag.models[(0, 1)] = identify(stages())
    start(service, 'assist')
    bridge.feedback.update(velocity_rpm=1.5, position_deg=1179)
    for i in range(15):
        clock.step()
        service.drag.tick()
    assert service.drag.active
    assert any(struct.unpack('<h', data[2:])[0] > 0 for ident, data in bridge.motion_writes)
    assert all(data[:2] == b'\x1b\x0e' for ident, data in bridge.motion_writes)
    bridge.feedback['velocity_rpm'] = 0
    clock.step(); service.drag.tick()
    assert bridge.motion_writes[-1][1] == b'\x1b\x0e\x00\x00'
    service.drag.halt()


def test_reports_persist_but_models_do_not_auto_load(rig, tmp_path):
    service, clock, bridge = rig
    service.drag.directory = tmp_path
    start(service, 'baseline')
    for _ in range(90):
        clock.step(); service.drag.heartbeat(OWNER); service.drag.tick()
    assert not service.drag.active
    assert service.drag.last_result['completed']
    assert len(list(tmp_path.glob('*.json'))) == 1
    assert not DragController(service, tmp_path).models


def test_can_recovery_cancels_drag_and_invalidates_its_model(rig):
    service, clock, bridge = rig
    service.drag.models[(0, 1)] = identify(stages())
    start(service, 'assist')
    service.recover_can(0, lambda: {})
    assert not service.drag.active and not service.drag.models


@pytest.mark.parametrize('inertia', [.003, .006, .01])
def test_identification_on_quantized_physical_plant(inertia):
    from verification.simulate_free_drag import simulate
    report = simulate(inertia)
    assert report['completed'], report['reason']
    # One torque count is .01 Nm: allow half a count plus the unresolved
    # viscous contribution across this narrow, low-speed measurement range.
    assert report['model']['fc_positive_nm'] == pytest.approx(.035, abs=.006)
    assert report['model']['fc_negative_nm'] == pytest.approx(.045, abs=.006)
    assert max(abs(r['displacement_deg']) for r in report['samples']) < 20
    assert all(r['command_nm'] is None for r in report['samples'] if r['command_kind'] == 'velocity')
    assert max(abs(r['torque_nm']) for r in report['samples']) <= .18


def test_static_breakaway_effort_is_not_used_as_running_friction():
    from verification.simulate_free_drag import simulate
    report = simulate(.015, static_friction=.15)
    assert report['completed'], report['reason']
    assert report['model']['fc_positive_nm'] < .06
    assert report['model']['fc_negative_nm'] < .07


def test_calibration_velocity_encoding_and_permissions():
    from protocol import motion_command, motor_payload
    from rdk_transport import encode_frame
    data, effective = motion_command('velocity', -.75, 1.5, 2)
    assert data == bytes.fromhex('1e0eceff2100') and effective == -.75
    with pytest.raises(PermissionError): encode_frame(4, data)
    with pytest.raises(ValueError): motor_payload(127, data)
    assert len(encode_frame(4, data, True)) == 16
    with pytest.raises(ValueError): motor_payload(4, bytes.fromhex('1f0e000032000400'))


def test_wrong_direction_cannot_produce_model(rig):
    service, clock, bridge = rig
    start(service)
    for _ in range(35):
        clock.step(); service.drag.heartbeat(OWNER); service.drag.tick()
    assert service.drag.active[(0, 1)]['phase'] == '稳速辨识'
    bridge.feedback['position_deg'] = -.6
    clock.step(); service.drag.tick()
    assert not service.drag.active and not service.drag.models
    assert '方向' in service.drag.last_result['reason']


def test_identification_failure_remains_visible_after_baseline(rig):
    service, clock, bridge = rig
    start(service)
    service.drag.halt(reason='未形成稳定样本')
    start(service, 'baseline')
    service.drag.halt(reason='对照完成', completed=True)
    result = service.drag.snapshot()
    assert result['last_result']['completed']
    assert result['calibration_results']['0:1']['reason'] == '未形成稳定样本'
    assert not result['calibration_results']['0:1']['completed']


def test_missing_stop_feedback_cannot_claim_success(rig):
    service, clock, bridge = rig
    start(service, 'baseline')
    bridge.failure = 'missing'
    service.drag.halt(reason='到时', completed=True)
    assert not service.drag.last_result['completed']
    assert len(service.drag.last_result['stop_errors']) == 2


def test_manual_tuning_without_calibration_can_update_during_human_motion(rig):
    service, clock, bridge = rig
    start(service, 'tune', coulomb_nm=.05)
    hand_steps(service, clock, bridge, 2., 20)
    assert service.drag.active[(0, 1)]['command'] == .05
    start(service, 'tune', coulomb_nm=.07)
    assert service.drag.active[(0, 1)]['assist_ramp'] == pytest.approx(.05)
    hand_steps(service, clock, bridge, 2.)
    assert service.drag.active[(0, 1)]['command'] <= .07
    assert not service.drag.models  # Manual tuning is never represented as a measured model.
    service.drag.halt()
    assert service.drag.reports[(0, 1)]['tuning_model']['source'] == 'manual_tuning'


def test_breakaway_needs_encoder_motion_and_expires_without_continued_movement(rig):
    service, clock, bridge = rig
    start(service, 'tune', coulomb_nm=.05)
    for _ in range(20):
        clock.step(); service.drag.heartbeat(OWNER); service.drag.tick()
    c = service.drag.active[(0, 1)]
    assert c['command'] == 0
    hand_start(service, clock, bridge)
    for _ in range(3): clock.step(); service.drag.tick()
    assert c['command'] == .20
    bridge.feedback['velocity_rpm'] = 0
    for _ in range(9): clock.step(); service.drag.tick()
    assert c['command'] == 0
    assert any(r['breakaway_active'] for r in c['samples'])


def test_manual_human_motion_at_50_rpm_keeps_compensation(rig):
    service, clock, bridge = rig
    start(service, 'tune', coulomb_nm=.05)
    hand_steps(service, clock, bridge, 50, 5)
    assert service.drag.active[(0, 1)]['command'] == .05


@pytest.mark.parametrize('series,firmware,fc,boost', [('3532', '0.6.6', .12, .30), ('4530', '0.6.6', .4, 1.), ('5036', '0.6.5', 1.2, 3.)])
def test_all_models_reach_their_own_compensation_not_old_3532_cap(rig, series, firmware, fc, boost):
    service, clock, bridge = rig
    service.nodes[(0, 1)].update(model=series+'_0', firmware=firmware)
    start(service, 'tune', coulomb_nm=fc, breakaway_nm=boost)
    hand_start(service, clock, bridge)
    for _ in range(3): clock.step(); service.drag.tick()
    assert service.drag.active[(0, 1)]['command'] == pytest.approx(boost, abs=.011)
    hand_steps(service, clock, bridge, 5, 20)
    assert service.drag.active[(0, 1)]['command'] == pytest.approx(fc)
    with pytest.raises(ValueError): start(service, 'tune', coulomb_nm=fc+.01, breakaway_nm=boost)
    with pytest.raises(ValueError): start(service, 'tune', coulomb_nm=fc, breakaway_nm=boost+.01)


@pytest.mark.parametrize('direction', [-1, 1])
def test_5036_direction_uses_encoder_despite_opposite_nonzero_torque(rig, direction):
    service, clock, bridge = rig
    service.nodes[(0, 1)].update(model='5036_0', firmware='0.6.5')
    bridge.feedback['torque_nm'] = -.35 * direction
    start(service, 'tune', coulomb_nm=.05, breakaway_nm=.2)
    for _ in range(10): clock.step(); service.drag.tick()
    assert service.drag.active[(0, 1)]['command'] == 0  # Torque alone never starts assistance.
    hand_start(service, clock, bridge, direction)
    for _ in range(3): clock.step(); service.drag.tick()
    assert service.drag.active[(0, 1)]['command'] == pytest.approx(.2*direction)
    hand_steps(service, clock, bridge, -2*direction, 3)
    assert service.drag.active[(0, 1)]['command'] == 0  # Recoil is never immediately assisted.
    hand_steps(service, clock, bridge, 0, 12)
    hand_steps(service, clock, bridge, -2*direction, 10)
    assert service.drag.active[(0, 1)]['command'] == pytest.approx(-.05*direction)
    assert not service.drag.models


def test_saved_tuning_survives_restart_isolated_by_id_model_and_firmware(rig, tmp_path):
    service, clock, bridge = rig
    service.drag.directory = tmp_path
    service.nodes[(0, 1)].update(model='5036_0', firmware='0.6.5')
    start(service, 'tune', coulomb_nm=.3, breakaway_nm=.7)
    service.drag.halt()
    restored = DragController(service, tmp_path, clock=clock)
    assert not restored.active and not restored.models
    assert restored.settings((0, 1))['defaults'] == dict(coulomb_nm=.3, breakaway_nm=.7)
    service.nodes[(0, 2)] = dict(service.nodes[(0, 1)], id=2)
    assert restored.settings((0, 2))['defaults'] == dict(coulomb_nm=.25, breakaway_nm=.3)
    service.nodes[(0, 1)]['model'] = '3532_0'
    assert not restored.settings((0, 1))['saved']
    assert '0:1' not in service.drag.snapshot()['tuning']
    service.nodes[(0, 1)].update(model='5036_0', firmware='0.6.6')
    assert restored.settings((0, 1))['defaults'] == dict(coulomb_nm=.2, breakaway_nm=.25)


def test_other_models_support_baseline_but_not_unvalidated_identification(rig):
    service, clock, bridge = rig
    service.nodes[(0, 1)].update(model='5036_0', firmware='0.6.5')
    assert not service.drag.snapshot()['motors']['0:1']['calibration_available']
    with pytest.raises(ValueError, match='手动减阻'): start(service, 'calibrate')
    with pytest.raises(ValueError, match='手动减阻'): start(service, 'assist')
    start(service, 'baseline')
    bridge.feedback['torque_nm'] = .35
    clock.step(); service.drag.tick()
    assert service.drag.active[(0, 1)]['command'] == 0
    service.drag.halt()
    service.nodes[(0, 1)]['model'] = 'unknown'
    assert service.drag.snapshot()['motors']['0:1'] is None
    with pytest.raises(ValueError, match='型号'): start(service, 'tune')


def test_5036_high_speed_fade_and_feedback_limit_are_model_specific(rig):
    service, clock, bridge = rig
    service.nodes[(0, 1)].update(model='5036_0', firmware='0.6.5')
    limits = manual_profile(service.nodes[(0, 1)])
    assert (limits['fade_start_rpm'], limits['fade_stop_rpm'], limits['speed_limit_rpm']) == (40, 60, 80)
    start(service, 'tune', coulomb_nm=.05, breakaway_nm=.2)
    hand_steps(service, clock, bridge, 50, 5)
    assert service.drag.active[(0, 1)]['command'] == .02
    hand_steps(service, clock, bridge, 60, 5)
    assert service.drag.active[(0, 1)]['command'] == 0
    bridge.feedback['velocity_rpm'] = 80.01
    clock.step(); service.drag.tick()
    assert not service.drag.active
