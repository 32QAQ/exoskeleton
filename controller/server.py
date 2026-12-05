"""Local-only web console. SSH transports serialized RPC to the controller."""
import argparse
import atexit
import copy
import ipaddress
import json
import mimetypes
import os
import secrets
import shlex
import socket
import subprocess
import threading
import time
import webbrowser
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse, unquote

ROOT = Path(__file__).resolve().parent
TOKEN = secrets.token_urlsafe(32)


from rdk_local import Local
from arm_preparation import ArmPreparation
from protocol import integer
from visualization import Visualization
from drag_presets import follow_targets


class Console:
    def __init__(self):
        self.lock = threading.RLock()
        self.remote = None
        self.demo = None
        self.state = {'app': 'hightorque-console', 'connected': False, 'demo': False, 'nodes': [], 'buses': {}, 'ports': [0], 'allow_control': False,
                      'status': '未连接主控', 'events': [], 'sample_hz': 0}
        self.last_browser = time.monotonic()
        self.defaults = {'host': 'RDK X5 / can0', 'user': '', 'bind': ''}
        self.last_poll = 0
        self.motion_event_seq = 0
        self.arm = ArmPreparation(ROOT / 'config' / 'left_arm.json', ROOT / 'calibration' / 'candidates')
        self.visualization = Visualization(ROOT / 'config' / 'visualization.json')
        self.running = True
        threading.Thread(target=self.worker, daemon=True).start()

    def event(self, level, text, detail=None):
        item = {'time': datetime.now().astimezone().isoformat(timespec='seconds'), 'level': level, 'text': text}
        if detail:
            item['detail'] = detail
        self.state['events'] = (self.state['events'] + [item])[-100:]
        (ROOT / 'logs').mkdir(exist_ok=True)
        with (ROOT / 'logs' / (datetime.now().strftime('%Y-%m-%d') + '.jsonl')).open('a', encoding='utf-8') as stream:
            stream.write(json.dumps(item, ensure_ascii=False) + '\n')

    def rpc(self, request):
        if self.demo:
            return self.demo.rpc(request)
        if not self.remote:
            raise RuntimeError('请先连接主控')
        return self.remote.rpc(request)

    def accept_snapshot(self, snapshot):
        self.state.update(snapshot)
        for event in snapshot.get('motion', {}).get('events', []):
            if event['seq'] > self.motion_event_seq:
                self.event(event['level'], event['text'], event.get('detail'))
                self.motion_event_seq = event['seq']

    def disconnect(self, reason='已断开，RDK CAN 已释放'):
        with self.lock:
            if self.remote:
                self.remote.close()
            if self.demo:
                self.demo.close()
            self.remote = self.demo = None
            self.state.update(connected=False, demo=False, allow_control=False, ports=[0], nodes=[], buses={},
                              free_drag={'active': [], 'models': {}, 'last_result': None, 'gravity': False}, game_feedback={'available':True, 'active':[], 'owner':None},
                              status=reason, sample_hz=0, motion={'active': [], 'events': [], 'recent_runs': []})
            for node in self.state['nodes']:
                node['online'] = False

    def connect(self, req):
        with self.lock:
            self.disconnect()
            self.state.update(nodes=[], buses={}, events=[], demo=False, status='正在连接')
            self.motion_event_seq = 0
            if req.get('demo') is True:
                from simulator import Demo
                self.demo = Demo()
                info = {'ports': list(range(7)), 'paused_pid': None}
                self.state['demo'] = True
            else:
                self.remote = Local()
                info = self.remote.info
                self.defaults['host'] = 'RDK X5 / ' + ', '.join(info['interfaces'].values())
            self.state['allow_control'] = bool(self.demo) or info.get('allow_control', False)
            self.state['backend'] = 'demo' if self.demo else 'socketcan'
            self.state.update(connected=True, ports=info['ports'], status='演示模式 · 无硬件连接' if self.demo else '主控已连接')
            self.last_browser = time.monotonic()
            self.event('info', self.state['status'])
            return dict(info, demo=bool(self.demo))

    def action(self, req):
        with self.lock:
            op = req.get('op')
            if op in ('game_feedback_start', 'game_feedback_frame', 'game_feedback_release'):
                if op == 'game_feedback_start':
                    mapped = {(m['port'], m['motor_id']):m for m in self.visualization.config['joints'].values()}
                    for target in req.get('targets', []):
                        m = mapped.get((target.get('port'), target.get('id')))
                        if not m or m.get('reference_status') != 'verified':
                            raise ValueError('游戏反馈需要已核对的电机零位映射')
                result = self.rpc(req)
                self.accept_snapshot(self.rpc({'op':'snapshot'}))
                self.last_poll = time.monotonic()
                return result
            if op in ('visualization_save', 'visualization_reference', 'visualization_calibrate_zero', 'capture_joint_reference') and self.state.get('game_feedback', {}).get('active'):
                raise ValueError('请先停止游戏碰撞反馈，再更改参考或校准')
            if op == 'visualization_drag_start':
                targets = follow_targets(self.snapshot(), self.visualization.config, req.get('scope'))
                if not targets:
                    return dict(targets=[], message='等待所选手臂的映射电机上线')
                result = self.rpc(dict(op='drag_follow_start', owner=req.get('owner'), targets=targets))
                self.accept_snapshot(self.rpc({'op':'snapshot'}))
                self.last_poll = time.monotonic()
                self.event('success', result['message'], {'targets':targets})
                return result
            if op == 'visualization_save':
                return self.visualization.save(req.get('config'))
            if op == 'visualization_reference':
                return self.visualization.capture(self.snapshot(), req.get('joints'))
            if op == 'visualization_calibrate_zero':
                targets = self.visualization.calibration_plan(self.snapshot(), req)
                before = self.visualization.begin_calibration(targets, req['scope'])
                self.state['busy'] = True
                try:
                    result = self.rpc({'op':'calibrate_zero', 'targets':[
                        {'port':t['port'], 'id':t['id']} for t in targets]})
                    display = self.visualization.finish_calibration(targets, before, result)
                    try:
                        self.accept_snapshot(self.rpc({'op':'poll'}))
                        self.last_poll = time.monotonic()
                    except Exception as refresh_error:
                        display['message'] += ' 反馈刷新失败：'+str(refresh_error)
                    self.event('success' if result['complete'] else 'error', display['message'], result)
                    return display
                except Exception as error:
                    self.visualization.calibration_failed(error)
                    self.event('error', '垂臂校准中断：'+str(error))
                    raise
                finally:
                    self.state['busy'] = False
            if op == 'connect':
                return self.connect(req)
            if op == 'disconnect':
                self.disconnect()
                self.event('info', '连接已关闭')
                return {}
            if op == 'recover_can':
                port = integer(req.get('port'), 0, 6, 'CAN 通道')
                self.state['busy'] = True
                try:
                    # A failed worker may have disconnected already. Recovery
                    # must remain usable without a working CAN socket.
                    if not self.remote and not self.demo:
                        self.connect({})
                    result = self.rpc({'op': 'recover_can', 'port': port})
                    self.state['can_recovery'] = result
                    # Do not immediately poll a failed recovery and obscure its
                    # result with a second exception. The agent returns no stale
                    # nodes/socket for that port after a failed verification.
                    self.accept_snapshot(self.rpc({'op': 'snapshot'}))
                    self.last_poll = time.monotonic()
                    self.event('success' if result['recovered'] else 'error', result['message'], result)
                    return result
                except Exception as error:
                    result = dict(port=port, recovered=False, time=time.time(),
                                  message='CAN 恢复未完成：' + str(error))
                    self.state['can_recovery'] = result
                    self.disconnect(result['message'])
                    self.event('error', result['message'])
                    raise
                finally:
                    self.state['busy'] = False
            if op == 'joint_preview':
                return self.arm.preview(self.snapshot(), req)
            if op == 'capture_joint_reference':
                if self.state.get('motion', {}).get('active') or self.state.get('free_drag', {}).get('active'):
                    raise ValueError('请先停止运动任务，再记录参考姿态')
                self.last_poll = time.monotonic()
                self.accept_snapshot(self.rpc({'op': 'poll'}))
                result = self.arm.capture_reference(self.snapshot())
                self.event('info', result['message'], {'file': result['file'], 'source': result['source']})
                return result
            if op == 'configure' and req.get('confirmed') is not True:
                raise ValueError('未确认配置操作')
            if op in ('control_heartbeat', 'control_release'):
                result = self.rpc(req)
                if op == 'control_release':
                    self.accept_snapshot(self.rpc({'op':'snapshot'}))
                    self.last_poll = time.monotonic()
                return result
            if op == 'drag_report':
                return self.rpc(req)
            if op not in ('scan', 'configure', 'stop', 'stop_all', 'control', 'drag_start'):
                raise ValueError('不支持的操作')
            self.state['busy'] = True
            try:
                result = self.rpc(req)
                self.accept_snapshot(self.rpc({'op': 'poll'}))
                message = result.get('message') or ('CAN%d 扫描完成，找到 %d 台电机' % (req['port'], len(result['found'])))
                self.event('success', message, {k: v for k, v in req.items() if k in ('op', 'action', 'port', 'id', 'new_id', 'items')})
                return result
            except Exception as e:
                self.event('error', str(e))
                raise
            finally:
                self.state['busy'] = False

    def snapshot(self):
        self.last_browser = time.monotonic()
        with self.lock:
            state = copy.deepcopy(self.state)
            elapsed = (time.monotonic() - self.last_poll) * 1000 if self.last_poll else 0
            for node in state['nodes']:
                if node.get('age_ms') is not None:
                    node['age_ms'] += int(elapsed)
                    node['online'] = state['connected'] and node['age_ms'] < 1500
            state['defaults'] = dict(self.defaults)
            state['visualization_revision'] = self.visualization.revision
            state['arm'] = self.arm.snapshot(state)
            mapped = {(j['port'], j['motor_id']): j for j in state['arm']['joints']}
            for node in state['nodes']:
                joint = mapped.get((node['port'], node['id']))
                if joint:
                    node['joint'] = {k: joint[k] for k in ('key', 'label', 'region', 'axis')}
            return state

    def worker(self):
        while self.running:
            time.sleep(.04)
            with self.lock:
                if not self.remote and not self.demo:
                    continue
                if time.monotonic() - self.last_browser > 15:
                    self.disconnect('界面超过 15 秒未响应，已自动释放连接')
                    continue
                try:
                    self.accept_snapshot(self.rpc({'op': 'poll'}))
                    # Agent node ages already include the CAN query duration.
                    # Add only time elapsed since this snapshot was received.
                    now = time.monotonic()
                    self.state['sample_hz'] = round(1 / (now - self.last_poll), 1) if self.last_poll else 0
                    self.last_poll = now
                except Exception as e:
                    self.event('error', '连接中断：' + str(e))
                    self.disconnect('连接中断，请重新连接')


CONSOLE = None


class Handler(BaseHTTPRequestHandler):
    # Reuse the SSH-forwarded TCP channel for telemetry polling over Wi-Fi.
    protocol_version = 'HTTP/1.1'
    disable_nagle_algorithm = True

    def log_message(self, format, *args):
        pass

    def trusted_host(self):
        return 'http://' + self.headers.get('Host', '') in self.trusted_origins()

    def trusted_origins(self):
        # SSH forwarding uses 18767 on the PC to avoid the original console.
        return {'http://%s:%d' % (host, port) for host in ('127.0.0.1', 'localhost')
                for port in (self.server.server_port, 18767)}

    def send_json(self, value, status=200):
        data = json.dumps(value, ensure_ascii=False).encode()
        self.send_response(status)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        if self.close_connection:
            self.send_header('Connection', 'close')
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if not self.trusted_host():
            return self.send_json({'error': 'Host rejected'}, 403)
        path = urlparse(self.path).path
        if path == '/api/state':
            return self.send_json(CONSOLE.snapshot())
        if path == '/api/joints':
            return self.send_json(CONSOLE.snapshot()['arm'])
        if path == '/api/visualization':
            return self.send_json(CONSOLE.visualization.snapshot())
        if path == '/api/session':
            return self.send_json({'token': TOKEN})
        assets = {'/': 'index.html', '/app.js': 'app.js', '/impedance.js': 'impedance.js', '/joints.js': 'joints.js', '/style.css': 'style.css', '/favicon.svg': 'favicon.svg'}
        assets['/free_drag.js'] = 'free_drag.js'
        if path.startswith('/robot/'):
            relative = unquote(path[len('/robot/'):]) or 'index.html'
            directory = (ROOT / 'static' / 'robot').resolve()
            target = (directory / relative).resolve()
            if directory not in target.parents or not target.is_file() or target.suffix.lower() not in ('.html', '.css', '.mjs', '.js', '.json', '.bin', '.stl', '.urdf', '.txt'):
                return self.send_json({'error': 'Not found'}, 404)
            assets[path] = 'robot/' + target.relative_to(directory).as_posix()
        if path not in assets:
            return self.send_json({'error': 'Not found'}, 404)
        data = (ROOT / 'static' / assets[path]).read_bytes()
        self.send_response(200)
        self.send_header('Content-Type', (mimetypes.guess_type(assets[path])[0] or 'application/octet-stream') + '; charset=utf-8')
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-cache')
        self.send_header('Content-Security-Policy', "default-src 'self'; script-src 'self'; style-src 'self'; img-src 'self' data:; connect-src 'self'; frame-ancestors 'none'")
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.end_headers()
        self.wfile.write(data)

    def do_POST(self):
        # Rejected POST bodies may be unread; never reuse their connection.
        self.close_connection = True
        if not self.trusted_host() or self.headers.get('X-Console-Token') != TOKEN:
            return self.send_json({'error': '本机会话校验失败，请刷新页面'}, 403)
        origin = self.headers.get('Origin')
        if origin and origin not in self.trusted_origins():
            return self.send_json({'error': 'Origin rejected'}, 403)
        if urlparse(self.path).path != '/api/action':
            return self.send_json({'error': 'Not found'}, 404)
        try:
            length = int(self.headers.get('Content-Length', '0'))
            if not 0 < length <= 16384:
                raise ValueError('请求大小无效')
            req = json.loads(self.rfile.read(length))
            if not isinstance(req, dict):
                raise ValueError('请求格式无效')
            CONSOLE.last_browser = time.monotonic()
            if req.get('op') == 'shutdown':
                CONSOLE.disconnect('上位机已关闭')
                self.send_json({'ok': True, 'result': {}})
                threading.Thread(target=self.server.shutdown, daemon=True).start()
                return
            result = CONSOLE.action(req)
            self.send_json({'ok': True, 'result': result})
        except Exception as e:
            self.send_json({'ok': False, 'error': str(e)}, 400)


def main():
    global CONSOLE
    parser = argparse.ArgumentParser()
    parser.add_argument('--port', type=int, default=18765)
    parser.add_argument('--open', action='store_true')
    args = parser.parse_args()
    import signal
    def shutdown_signal(signum, frame):
        raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM, shutdown_signal)
    CONSOLE = Console()
    atexit.register(CONSOLE.disconnect)
    server = ThreadingHTTPServer(('127.0.0.1', args.port), Handler)
    url = 'http://127.0.0.1:%d' % args.port
    print('HighTorque Console: ' + url, flush=True)
    if args.open:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        CONSOLE.running = False
        CONSOLE.disconnect()
        server.server_close()


if __name__ == '__main__':
    main()
