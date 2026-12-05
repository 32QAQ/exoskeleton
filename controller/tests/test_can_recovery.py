import copy
import json
import subprocess
import threading
import urllib.error
import urllib.request

import pytest
import rdk_transport as transport
import server as app
from agent import MotorService
from simulator import FakeBridge, Demo


def link(tx=0):
    return dict(flags=['UP'], mtu=16, txqlen=16, linkinfo=dict(
        info_kind='can', info_data=dict(state='ERROR-ACTIVE',
            bittiming=dict(bitrate=1000000, sample_point=.75, sjw=4),
            ctrlmode=['ONE-SHOT', 'BERR-REPORTING'], restart_ms=0,
            berr_counter=dict(tx=tx, rx=0))), stats=dict(bus_error=7))


def mock_link(monkeypatch, before=None, after=None):
    monkeypatch.setenv('HT_RDK_CAN_MAP', '{"0":"can0"}')
    states = iter([before or link(8), after or link()])
    monkeypatch.setattr(transport, 'link_info', lambda name: copy.deepcopy(next(states)))
    commands = []
    monkeypatch.setattr(transport.subprocess, 'run', lambda argv, **kw: commands.append(argv))
    return commands


@pytest.mark.parametrize('state', ['ERROR-ACTIVE', 'ERROR-PASSIVE', 'BUS-OFF', 'STOPPED'])
def test_reset_current_errors_preserves_timing_and_history(monkeypatch, state):
    before = link(8)
    before['linkinfo']['info_data']['state'] = state
    if state == 'STOPPED':
        before['flags'] = []
    commands = mock_link(monkeypatch, before)
    result = transport.recover_link('can0')
    assert commands == [['sudo', '-n', 'ip', 'link', 'set', 'dev', 'can0', s] for s in ('down', 'up')]
    assert result['settings_preserved']
    assert result['before']['linkinfo']['info_data']['berr_counter']['tx'] == 8
    assert result['after']['linkinfo']['info_data']['berr_counter']['tx'] == 0
    assert result['after']['stats']['bus_error'] == 7
    assert transport.recovery_settings(result['before']) == transport.recovery_settings(result['after'])


@pytest.mark.parametrize('interface', ['eth0', 'can1', 'can0; reboot', None])
def test_unmapped_interfaces_never_reach_system_commands(monkeypatch, interface):
    commands = mock_link(monkeypatch)
    with pytest.raises(ValueError):
        transport.recover_link(interface)
    assert not commands


@pytest.mark.parametrize('invalid', ['kind', 'bitrate', 'fd'])
def test_wrong_configuration_is_not_overwritten(monkeypatch, invalid):
    before = link(8)
    if invalid == 'kind': before['linkinfo']['info_kind'] = 'ether'
    if invalid == 'bitrate': before['linkinfo']['info_data']['bittiming']['bitrate'] = 500000
    if invalid == 'fd': before['linkinfo']['info_data']['ctrlmode'].append('FD')
    commands = mock_link(monkeypatch, before)
    with pytest.raises(RuntimeError): transport.recover_link('can0')
    assert not commands


@pytest.mark.parametrize('failure', ['down', 'up'])
def test_privilege_or_link_failure_is_reported_without_retry(monkeypatch, failure):
    mock_link(monkeypatch)
    commands = []
    def run(argv, **kwargs):
        commands.append(argv)
        if argv[-1] == failure:
            raise subprocess.CalledProcessError(1, argv, stderr='permission denied')
    monkeypatch.setattr(transport.subprocess, 'run', run)
    with pytest.raises(RuntimeError, match='permission denied'): transport.recover_link('can0')
    assert [c[-1] for c in commands] == (['down'] if failure == 'down' else ['down', 'up'])


@pytest.mark.parametrize('failure', ['errors', 'timing', 'down'])
def test_unhealthy_or_changed_link_does_not_report_success(monkeypatch, failure):
    after = link(8 if failure == 'errors' else 0)
    if failure == 'timing': after['linkinfo']['info_data']['bittiming']['sjw'] = 1
    if failure == 'down': after['flags'] = []
    mock_link(monkeypatch, after=after)
    with pytest.raises(RuntimeError): transport.recover_link('can0')


def residual_socket(monkeypatch, states, error_frame=None):
    monkeypatch.setenv('HT_RDK_CAN_MAP', '{"0":"can0"}')
    for name, value in dict(PF_CAN=29, SOL_CAN_RAW=101, CAN_RAW=1,
                            CAN_RAW_ERR_FILTER=2, CAN_RAW_RECV_OWN_MSGS=4).items():
        monkeypatch.setattr(transport.socket, name, value, raising=False)
    frames = []
    class Socket:
        closed = False
        def setsockopt(self, *args): pass
        def bind(self, address): assert address == ('can0',)
        def setblocking(self, value): assert value is False
        def send(self, frame): frames.append(frame)
        def recv(self, size): return error_frame
        def close(self): self.closed = True
    sock = Socket()
    monkeypatch.setattr(transport.socket, 'socket', lambda *args: sock)
    pending = [True] if error_frame else []
    monkeypatch.setattr(transport.select, 'select', lambda *args: ([sock] if pending and pending.pop() else [], [], []))
    samples = iter(states)
    monkeypatch.setattr(transport, 'link_info', lambda name: copy.deepcopy(next(samples)))
    commands = []
    monkeypatch.setattr(transport.subprocess, 'run', lambda argv, **kw: commands.append(argv))
    return frames, sock, commands


def test_mcan_residual_errors_require_real_progress_using_only_stop(monkeypatch):
    frames, sock, commands = residual_socket(monkeypatch, [link(8), link(8)] + [link(n) for n in range(7, -1, -1)])
    result = transport.recover_link('can0')
    assert frames == [transport.encode_frame(127, b'\x01\x0e')] * 8
    assert len(result['probes']) == 8 and sock.closed
    assert result['after']['linkinfo']['info_data']['berr_counter'] == dict(tx=0, rx=0)
    assert len(commands) == 2


@pytest.mark.parametrize('failure', ['stuck', 'increase', 'history', 'error_frame', 'timing', 'passive', 'high'])
def test_residual_probe_aborts_without_repeated_attempts(monkeypatch, failure):
    initial, after = link(8), link(7)
    error_frame = None
    if failure == 'stuck': after = link(8)
    if failure == 'increase': after = link(16)
    if failure == 'history': after['linkinfo']['info_xstats'] = dict(bus_error=1)
    if failure == 'error_frame': error_frame = transport.FRAME.pack(transport.ERR | 0x8, 8, bytes(8))
    if failure == 'timing': after['linkinfo']['info_data']['bittiming']['sjw'] = 1
    if failure == 'passive': initial['linkinfo']['info_data']['state'] = 'ERROR-PASSIVE'
    if failure == 'high': initial['linkinfo']['info_data']['berr_counter']['tx'] = 96
    frames, sock, commands = residual_socket(monkeypatch, [link(8), initial, after], error_frame)
    with pytest.raises(RuntimeError) as error: transport.recover_link('can0')
    assert error.value.recovery['interface_reset'] is True
    assert len(frames) == (0 if failure in ('passive', 'high') else 1)
    if frames: assert sock.closed
    assert all(frame == transport.encode_frame(127, b'\x01\x0e') for frame in frames)


class RecordedBridge(FakeBridge):
    def __init__(self, port, failure=None):
        super().__init__(port)
        self.calls = []
        self.closed = False
        self.failure = failure
        if failure == 'empty': self.motors.clear()

    def query(self, ident, data, wait=.015):
        self.calls.append((ident, data))
        if self.failure == 'stop' and data == b'\x01\x0e':
            raise OSError('STOP send failed')
        replies = super().query(ident, data, wait)
        if self.failure == 'duplicate' and ident != 127 and data == b'\x00\x0e':
            return replies + replies
        return replies

    def refresh_status(self):
        if self.failure == 'recurrent': self.bus['tx_errors'] = 8

    def close(self):
        self.closed = True
        if self.failure == 'close': raise OSError('close failed')


def active_service():
    service = MotorService(RecordedBridge)
    for port in (0, 1): service.scan(port)
    service.motion.start(dict(owner='recovery-test-owner', ready=True, items=[
        dict(port=p, id=1, mode='velocity', target=1, duration=5,
             speed_limit=2, torque_limit=.8) for p in (0, 1)]))
    return service


def test_cancel_all_tasks_before_reset_replace_latched_socket_stop_then_reads():
    service = active_service()
    old, other = service.bridges[0], service.bridges[1]
    old.bus['tx_errors'] = 8
    old.failure = 'stop'
    def reset():
        assert not service.motion.active and service.motion.owner is None
        assert old.closed and 0 not in service.bridges
        assert not any(p == 0 for p, i in service.nodes)
        assert other.calls[-2:] == [(1, b'\x01\x0e')] * 2
        return {'settings_preserved': True}
    report = service.recover_can(0, reset)
    fresh = service.bridges[0]
    assert fresh is not old and report['recovered'] and report['stop_verified']
    assert report['previous_bus']['tx_errors'] == 8 and report['warnings']
    assert report['found'] == [1] and report['bus']['tx_errors'] == 0
    assert fresh.calls[0] == (127, b'\x01\x0e')
    assert all(data in transport.READS + (b'\x01\x0e',) for ident, data in fresh.calls)
    assert not fresh.motion_writes and not fresh.writes
    service.motion.tick()
    assert not service.motion.active and not fresh.motion_writes
    assert service.bridges[1] is other


@pytest.mark.parametrize('failure', ['empty', 'duplicate', 'recurrent', 'stop', 'reset', 'close'])
def test_failure_removes_stale_nodes_and_never_restores_tasks(failure):
    service = active_service()
    old = service.bridges[0]
    if failure == 'close': old.failure = failure
    fresh = RecordedBridge(0, failure)
    service.factory = lambda p: fresh
    resets = []
    def reset():
        resets.append(True)
        assert not service.motion.active
        if failure == 'reset': raise RuntimeError('reset failed')
        return {}
    report = service.recover_can(0, reset)
    assert not report['recovered'] and '恢复失败' in report['message']
    assert not service.motion.active and service.motion.owner is None
    assert 0 not in service.bridges and not any(p == 0 for p, i in service.nodes)
    assert service.nodes[(1, 1)]
    if failure == 'close': assert not resets
    elif failure != 'reset': assert fresh.closed
    assert not fresh.motion_writes


def test_demo_recovery_never_calls_system_reset(monkeypatch):
    def forbidden(*args, **kwargs): raise AssertionError('hardware reset in demo')
    monkeypatch.setattr(transport, 'recover_link', forbidden)
    monkeypatch.setattr(transport.subprocess, 'run', forbidden)
    demo = Demo()
    try:
        result = demo.rpc(dict(op='recover_can', port=0))
        assert result['recovered'] and result['reset']['simulation']
        assert result['message'].startswith('[演示]')
        assert not demo.rpc(dict(op='snapshot'))['motion']['active']
    finally: demo.close()


@pytest.fixture
def console(monkeypatch):
    monkeypatch.setattr(app.Console, 'worker', lambda self: None)
    value = app.Console()
    monkeypatch.setattr(value, 'event', lambda *args: None)
    yield value
    value.running = False
    value.disconnect()


@pytest.mark.parametrize('recovered', [True, False])
def test_disconnected_recovery_connects_and_keeps_result_without_poll(console, monkeypatch, recovered):
    calls = []
    result = dict(recovered=recovered, message='test result', port=0)
    class Local:
        info = dict(ports=[0], interfaces={0: 'can0'}, allow_control=False)
        def rpc(self, request):
            calls.append(request)
            if request['op'] == 'recover_can': return result
            assert request['op'] == 'snapshot'
            return dict(nodes=[], buses={}, motion=dict(active=[]))
        def close(self): pass
    monkeypatch.setattr(app, 'Local', Local)
    assert console.action(dict(op='recover_can', port=0, interface='eth0')) == result
    assert calls == [dict(op='recover_can', port=0), dict(op='snapshot')]
    assert console.state['can_recovery'] == result and not console.state['busy']
    console.disconnect()
    assert console.state['can_recovery'] == result


@pytest.mark.parametrize('port', [None, True, '0', -1, 7])
def test_invalid_port_never_connects_or_resets(console, monkeypatch, port):
    def forbidden(*args): raise AssertionError('invalid port reached connect')
    monkeypatch.setattr(console, 'connect', forbidden)
    with pytest.raises(ValueError): console.action(dict(op='recover_can', port=port))


def test_recovery_http_requires_local_host_origin_and_token(console, monkeypatch):
    monkeypatch.setattr(app, 'CONSOLE', console)
    calls = []
    monkeypatch.setattr(console, 'action', lambda req: calls.append(req) or {'recovered': True})
    http = app.ThreadingHTTPServer(('127.0.0.1', 0), app.Handler)
    thread = threading.Thread(target=http.serve_forever, daemon=True)
    thread.start()
    url = 'http://127.0.0.1:%d/api/action' % http.server_port
    headers = dict(Host='127.0.0.1:18767', Origin='http://127.0.0.1:18767')
    body = b'{"op":"recover_can","port":0}'
    try:
        for overrides in ({}, {'Host': 'evil.example', 'X-Console-Token': app.TOKEN},
                          {'Origin': 'http://evil.example', 'X-Console-Token': app.TOKEN}):
            req = urllib.request.Request(url, data=body, headers={**headers, **overrides})
            with pytest.raises(urllib.error.HTTPError) as error: urllib.request.urlopen(req)
            assert error.value.code == 403
        assert not calls
        req = urllib.request.Request(url, data=body, headers={**headers, 'X-Console-Token': app.TOKEN})
        with urllib.request.urlopen(req) as response: assert json.load(response)['ok']
        assert calls == [dict(op='recover_can', port=0)]
    finally:
        http.shutdown()
        http.server_close()
        thread.join()
