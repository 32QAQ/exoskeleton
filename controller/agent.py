"""Runs on the controller via SSH stdin/stdout JSON RPC; no network listener."""
import glob
import json
import os
import select
import signal
import subprocess
import sys
import time
from pathlib import Path
from protocol import Bridge, integer
from motion import MotionController
from motor_profiles import profile_for
from free_drag import DragController
from game_feedback import GameFeedback


class MotorService:
    def __init__(self, factory=Bridge, drag_directory=None):
        self.factory = factory
        self.bridges = {}
        self.nodes = {}
        self.motion = MotionController(self)
        self.drag = DragController(self, drag_directory)
        self.game = GameFeedback(self)
        self.poll_cursor = 0

    def tick(self):
        self.motion.tick()
        self.drag.tick()
        self.game.tick()

    def bridge(self, port):
        integer(port, 0, 6, 'CAN 通道')
        if port not in self.bridges:
            self.bridges[port] = self.factory(port)
        return self.bridges[port]

    def update(self, port, messages):
        for msg in messages:
            if not any(k in msg for k in ('state', 'firmware', 'hardware', 'model')):
                continue
            key = (port, msg['id'])
            node = self.nodes.setdefault(key, {'port': port, 'id': msg['id'], 'last_seen': 0,
                                                'requests': 0, 'responses': 0, 'pending_save': False,
                                                'config_status': 'unverified'})
            node.update({k: v for k, v in msg.items() if k != 'state'})
            if msg.get('state'):
                node['last_seen'] = time.monotonic()
                node['responses'] += 1

    def scan(self, port, full=False):
        if self.motion.active or self.drag.active or self.game.active:
            raise RuntimeError('请先停止综合控制，再扫描总线')
        bridge = self.bridge(port)
        found = set()
        # Broadcast finds arbitrary IDs without flooding an empty bus.
        for _ in range(2):
            replies = bridge.query(127, b'\x00\x0e', .08)
            self.update(port, replies)
            found.update(m['id'] for m in replies if m.get('state'))
        if not found:
            self.update(port, bridge.query(1, b'\x00\x0e', .04))
            if (port, 1) in self.nodes and time.monotonic() - self.nodes[(port, 1)]['last_seen'] < 1:
                found.add(1)
        # Full scan only after a valid responder proves the link works. This
        # avoids driving an unconnected CAN controller into bus-off.
        if full and found:
            for motor_id in range(1, 127):
                replies = bridge.query(motor_id, b'\x00\x0e', .008)
                self.update(port, replies)
                found.update(m['id'] for m in replies if m.get('state'))
        for motor_id in sorted(found):
            for q in (4, 5, 7):
                self.update(port, bridge.query(motor_id, bytes([0, q]), .035))
        return {'found': sorted(found), 'warning': '同 ID 的多台电机无法可靠区分；配置时请只接一台。'}

    def poll(self):
        candidates = [(k, n) for k, n in self.nodes.items() if k not in self.motion.active and k not in self.drag.active and k not in self.game.active]
        if (self.motion.active or self.drag.active or self.game.active) and candidates:
            candidates = [candidates[self.poll_cursor % len(candidates)]]
            self.poll_cursor += 1
        for (port, motor_id), node in candidates:
            if time.monotonic() < node.get('_next_probe', 0):
                continue
            node['requests'] += 1
            self.update(port, self.bridge(port).query(motor_id, b'\x00\x0e'))
            node['_next_probe'] = time.monotonic() + (1 if time.monotonic()-node['last_seen'] > 1.5 else 0)
        return self.snapshot()

    def snapshot(self):
        now = time.monotonic()
        nodes = []
        for key in sorted(self.nodes):
            node = {k: v for k, v in self.nodes[key].items() if not k.startswith('_')}
            seen = node.pop('last_seen')
            node['age_ms'] = round((now - seen) * 1000) if seen else None
            node['online'] = bool(seen and now - seen < 1.5)
            node['profile'] = profile_for(node)
            nodes.append(node)
        return {'nodes': nodes, 'free_drag': self.drag.snapshot(), 'game_feedback': self.game.snapshot(), 'buses': {str(p): dict(b.bus, version=b.version)
                                        for p, b in self.bridges.items()}, 'time': time.time(), 'motion': self.motion.snapshot()}

    def stationary(self, port, motor_id):
        integer(motor_id, 1, 126, '电机 ID')
        bridge = self.bridge(port)
        values = []
        for _ in range(5):
            messages = bridge.query(motor_id, b'\x00\x0e', .025)
            self.update(port, messages)
            states = [m for m in messages if m.get('state')]
            if len(states) != 1 or states[0]['fault'] or abs(states[0]['velocity_rpm']) > .15:
                raise RuntimeError('电机离线、状态不唯一、存在故障或未静止；写入已阻止')
            if bridge.bus['fault'] or bridge.bus['tx_errors'] or bridge.bus['rx_errors']:
                raise RuntimeError('总线有错误；请先恢复稳定通信')
            values.append(states[0])
        if max(v['position_deg'] for v in values) - min(v['position_deg'] for v in values) > .15:
            raise RuntimeError('位置仍在变化；写入已阻止')
        return values[-1]

    def configure(self, action, port, motor_id, isolated, new_id=None):
        if isolated is not True:
            raise ValueError('请确认该通道只连接当前这一台电机')
        return self._configure(action, port, motor_id, new_id)

    def _configure(self, action, port, motor_id, new_id=None):
        if self.motion.active or self.drag.active or self.game.active:
            raise RuntimeError('请先停止综合控制，再修改 ID、零位或保存')
        integer(port, 0, 6, 'CAN 通道')
        integer(motor_id, 1, 126, '电机 ID')
        if action not in ('id', 'zero', 'save'):
            raise ValueError('未知配置操作')
        bridge = self.bridge(port)
        before = self.stationary(port, motor_id)
        if action == 'id':
            integer(new_id, 1, 126, '新 ID')
            if motor_id == new_id:
                raise ValueError('新旧 ID 相同')
            for _ in range(2):
                if any(m.get('state') for m in bridge.query(new_id, b'\x00\x0e', .04)):
                    raise RuntimeError('目标 ID 已有电机回应，不能覆盖')
        # STOP before changing the coordinate system; never enable or rotate.
        bridge.query(motor_id, b'\x01\x0e', .04)
        self.stationary(port, motor_id)
        # A lost reply must not leave the UI claiming an unchanged/saved state.
        self.nodes[(port, motor_id)].update(pending_save=True, config_status='unknown')
        if action == 'id':
            replies = bridge.query(motor_id, b'\x03\x03\x04' + bytes([new_id]), .12)
            time.sleep(.08)
            after = []
            for _ in range(3):
                after.extend(m for m in bridge.query(new_id, b'\x00\x0e', .04) if m.get('state'))
            old_present = any(m.get('state') for m in bridge.query(motor_id, b'\x00\x0e', .04))
            if len(after) != 3 or old_present or any(m.get('ack', 0) != 0 for m in replies):
                self.scan(port)
                if (port, new_id) in self.nodes:
                    self.nodes[(port, new_id)].update(pending_save=True, config_status='unknown')
                raise RuntimeError('改 ID 指令已发出，但回读未完整确认；不要重试写入，请重新扫描核对新旧 ID')
            previous = self.nodes.pop((port, motor_id), {})
            previous.update(id=new_id, last_seen=0, pending_save=True, config_status='unsaved')
            self.nodes[(port, new_id)] = previous
            self.update(port, after)
            result = {'action': action, 'old_id': motor_id, 'new_id': new_id,
                      'verified': True, 'message': '新 ID 已回读确认；如需断电保留，请单独保存。'}
        elif action == 'zero':
            replies = bridge.query(motor_id, b'\x03\x03\x03', .15)
            time.sleep(.1)
            after = self.stationary(port, motor_id)
            acks = [m['ack'] for m in replies if 'ack' in m]
            if abs(after['position_deg']) > .5 or not acks or any(a != 0 for a in acks):
                raise RuntimeError('零位指令已发出，但未同时获得成功确认与零附近的位置；请核对状态，不要重复写入')
            self.nodes[(port, motor_id)].update(pending_save=True, config_status='unsaved')
            result = {'action': action, 'verified': True, 'before_deg': before['position_deg'],
                      'after_deg': after['position_deg'], 'message': '当前零位已回读确认；如需断电保留，请单独保存。'}
        else:
            replies = bridge.query(motor_id, b'\x03\x03\x02', .3)
            acks = [m['ack'] for m in replies if 'ack' in m]
            # A status reply cannot prove that flash was written.
            if 0 not in acks or any(a != 0 for a in acks):
                raise RuntimeError('保存指令已发送，但没有收到明确成功确认；断电保存状态未知，请勿反复写入')
            self.nodes[(port, motor_id)].update(pending_save=False, config_status='saved')
            result = {'action': action, 'verified': True,
                      'message': '电机已确认保存指令；断电保持需在重新上电后复核。'}
        result['port'] = port
        return result

    def calibrate_zero(self, targets):
        """Address each known ID individually; no broadcast, ID change or motion target."""
        if self.motion.active or self.drag.active or self.game.active:
            raise RuntimeError('请先停止综合控制和减阻任务，再校准零位')
        if not isinstance(targets, list) or not 1 <= len(targets) <= 8:
            raise ValueError('校准目标必须为 1–8 台电机')
        keys = set()
        for target in targets:
            key = (integer(target.get('port'), 0, 6, 'CAN 通道'), integer(target.get('id'), 1, 126, '电机 ID'))
            if key in keys or key not in self.nodes:
                raise ValueError('校准目标重复或尚未扫描发现')
            keys.add(key)
        results = [dict(port=t['port'], id=t['id'], status='not_started', zero_verified=False,
                        save_verified=False) for t in targets]
        for result in results:
            try: self.stationary(result['port'], result['id'])
            except Exception as error:
                result['error'] = str(error)
                return dict(results=results, complete=False, preflight_error=str(error))
        for result in results:
            result['status'] = 'uncertain'
            try:
                zero = self._configure('zero', result['port'], result['id'])
                result.update(zero_verified=True, before_deg=zero['before_deg'], after_deg=zero['after_deg'], status='zeroed')
                saved = self._configure('save', result['port'], result['id'])
                result.update(save_verified=saved['verified'], status='saved')
            except Exception as error:
                result['error'] = str(error)
                break
        return dict(results=results, complete=all(r['save_verified'] for r in results))

    def stop(self, port, motor_id=None):
        bridge = self.bridge(port)
        if motor_id is not None:
            integer(motor_id, 1, 126, '电机 ID')
        self.motion.halt(port, motor_id)
        self.drag.halt(port, motor_id)
        if any(k[0]==port and (motor_id is None or k[1]==motor_id) for k in self.game.active):
            self.game.halt(reason='工作台停止电机')
        # Keep the other IDs serviced while confirming a single-ID stop. Three
        # blocking 40 ms retries would violate the impedance loop's 100 ms guard.
        self.tick()
        for _ in range(3):
            self.update(port, bridge.query(motor_id or 127, b'\x01\x0e', .006 if self.motion.active or self.drag.active or self.game.active else .04))
            self.tick()
        if not self.motion.active and not self.drag.active:
            self.poll()
        relevant = [n for (p, i), n in self.nodes.items() if p == port and (motor_id is None or i == motor_id)]
        verified = bool(relevant) and all(time.monotonic() - n['last_seen'] < .5 and
                                         abs(n.get('velocity_rpm', 99)) < .15 for n in relevant)
        return {'sent': True, 'verified': verified,
                'message': '已发送自由停止指令。' + ('已发现电机的速度回读接近零。' if verified else '未能确认所有电机停转。')}

    def stop_all(self):
        self.motion.halt(reason='全部停止')
        self.drag.halt(reason='全部停止')
        self.game.halt(reason='全部停止')
        results = [self.stop(port) for port in list(self.bridges)]
        verified = bool(results) and all(r['verified'] for r in results)
        return {'verified': verified, 'message': '已向所有已接管通道发送停止。' + ('已发现电机回读接近零。' if verified else '部分通道停转尚未确认。')}

    def recover_can(self, port, reset_interface):
        """Cancel motion, release old socket, reset and verify fresh responders."""
        integer(port, 0, 6, 'CAN 通道')
        report = dict(port=port, recovered=False, interface_reset=False, found=[],
                      time=time.time(), stop_verified=False, warnings=[])
        # The reset blocks polling, so cancel all local tasks first, not just
        # the selected port. No targets/owners are restored after recovery.
        self.motion.halt(reason='手动恢复 CAN，已撤销全部控制任务')
        self.drag.halt(reason='手动恢复 CAN，已撤销减阻任务')
        self.game.halt(reason='恢复 CAN，已撤销游戏反馈')
        self.drag.models = {k:v for k,v in self.drag.models.items() if k[0] != port}
        old = self.bridges.pop(port, None)
        self.nodes = {key: value for key, value in self.nodes.items() if key[0] != port}
        bridge = None
        try:
            if old is not None:
                report['previous_bus'] = dict(old.bus)
                try:
                    old.query(127, b'\x01\x0e', .02)
                except Exception as error:
                    report['warnings'].append('恢复前停止发送未确认：' + str(error))
                # A close failure must report failure without resetting a link
                # whose old socket may still be alive.
                old.close()
            report['reset'] = reset_interface()
            report['interface_reset'] = True
            bridge = self.bridge(port)  # New socket: never reuse a latched error.
            # Faults may have prevented the previous STOP from reaching motors.
            # Send STOP again before any discovery, never resend old targets.
            bridge.query(127, b'\x01\x0e', .04)
            found = self.scan(port)['found']
            if not found:
                raise RuntimeError('未发现电机，请检查供电、接线和终端电阻')
            values = []
            for ident in found:
                replies = [r for r in bridge.query(ident, b'\x00\x0e') if r.get('state')]
                if len(replies) != 1:
                    raise RuntimeError('ID%d 未返回唯一的新鲜状态' % ident)
                self.update(port, replies)
                values.extend(replies)
            if hasattr(bridge, 'refresh_status'):
                bridge.last_status = 0
                bridge.refresh_status()
            report['bus'] = dict(bridge.bus)
            if any(bridge.bus[k] for k in ('fault', 'tx_errors', 'rx_errors')):
                raise RuntimeError('回读期间 CAN 再次出现错误')
            report.update(recovered=True, found=found,
                          stop_verified=all(abs(v['velocity_rpm']) <= .15 for v in values))
            report['message'] = 'CAN%d 已恢复，发现 %d 台电机，当前 TX/RX 错误为 0；原运动任务已取消。' % (port, len(found))
            if not report['stop_verified']:
                report['message'] += '已发送停止，但仍有电机回读转速不为零。'
        except Exception as error:
            if hasattr(error, 'recovery'):
                report['reset'] = error.recovery
                report['interface_reset'] = error.recovery['interface_reset']
            if bridge is not None:
                report['bus'] = dict(bridge.bus)
                self.bridges.pop(port, None)
                try:
                    bridge.close()
                except Exception as close_error:
                    report['warnings'].append('关闭失败连接时发生异常：' + str(close_error))
            self.nodes = {key: value for key, value in self.nodes.items() if key[0] != port}
            report['message'] = 'CAN%d 恢复失败：%s；原运动任务不会自动恢复。' % (port, error)
        self.motion.event(report['message'], 'info' if report['recovered'] else 'error')
        return report

    def close(self):
        self.motion.halt(reason='连接关闭，已发送停止')
        self.drag.halt(reason='连接关闭，已停止减阻 demo')
        self.game.halt(reason='连接关闭，已停止游戏反馈')
        for bridge in self.bridges.values():
            try:
                bridge.close()
            except Exception:
                pass


class OwnerGuard:
    def __init__(self):
        self.pid = None
        self.lockfile = None

    def acquire(self):
        import fcntl
        self.lockfile = open('/tmp/hightorque-rdk-controller.lock', 'a')
        fcntl.flock(self.lockfile, fcntl.LOCK_EX | fcntl.LOCK_NB)

    def close(self):
        if self.lockfile:
            self.lockfile.close()


def main():
    from rdk_transport import SocketCANBridge, interfaces, recover_link
    mapping = interfaces()
    allow_control = os.environ.get('HT_RDK_ALLOW_CONTROL') == '1'
    guard, service = OwnerGuard(), MotorService(SocketCANBridge, Path(__file__).parent / 'calibration' / 'free_drag')
    def interrupted(signum, frame):
        raise SystemExit()
    for sig in (signal.SIGHUP, signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, interrupted)
    try:
        guard.acquire()
        last_input = time.monotonic()
        while True:
            service.tick()
            # If the local server/browser disappears, release the serial owner.
            if not select.select([sys.stdin], [], [], .01 if service.drag.active or service.game.active else .02 if service.motion.active else 1)[0]:
                if time.monotonic() - last_input > 20:
                    break
                continue
            line = sys.stdin.readline()
            if not line:
                break
            last_input = time.monotonic()
            try:
                req = json.loads(line)
                op = req.get('op')
                if op in ('control', 'configure', 'drag_start', 'drag_follow_start', 'calibrate_zero', 'game_feedback_start', 'game_feedback_frame') and not allow_control:
                    raise PermissionError('RDK 当前为读取模式，运动和配置写入尚未开启')
                if op in ('scan', 'stop', 'configure', 'recover_can', 'drag_start', 'drag_report') and (type(req.get('port')) is not int or req['port'] not in mapping):
                    raise ValueError('RDK 未映射该 CAN 通道')
                if op == 'hello':
                    value = {'agent': '1.3.0-rdk.1', 'paused_pid': None, 'ports': sorted(mapping),
                             'interfaces': mapping, 'allow_control': allow_control, 'backend': 'socketcan'}
                elif op == 'scan':
                    value = service.scan(req['port'], req.get('full') is True)
                elif op == 'poll':
                    value = service.poll()
                elif op == 'snapshot':
                    value = service.snapshot()
                elif op == 'configure':
                    value = service.configure(req['action'], req['port'], req['id'],
                                              req.get('isolated'), req.get('new_id'))
                elif op == 'calibrate_zero':
                    value = service.calibrate_zero(req.get('targets'))
                elif op == 'stop':
                    value = service.stop(req['port'], req.get('id'))
                elif op == 'stop_all':
                    value = service.stop_all()
                elif op == 'recover_can':
                    value = service.recover_can(req['port'], lambda: recover_link(mapping[req['port']]))
                elif op == 'control':
                    value = service.motion.start(req)
                elif op == 'drag_start':
                    value = service.drag.start(req)
                elif op == 'drag_follow_start':
                    if any(t.get('port') not in mapping for t in req.get('targets', [])):
                        raise ValueError('RDK 未映射该 CAN 通道')
                    value = service.drag.start_follow(req)
                elif op == 'drag_report':
                    ident = integer(req.get('id'), 1, 126, '电机 ID')
                    value = service.drag.reports.get((req['port'], ident), {})
                elif op == 'game_feedback_start':
                    value = service.game.start(req)
                elif op == 'game_feedback_frame':
                    value = service.game.frame(req)
                elif op == 'game_feedback_release':
                    value = service.game.release(req.get('owner'))
                elif op == 'control_heartbeat':
                    value = service.motion.heartbeat(req.get('owner'))
                    service.drag.heartbeat(req.get('owner'))
                elif op == 'control_release':
                    if req.get('owner') == service.motion.owner:
                        service.motion.halt(reason='控制页面离开或撤销就绪')
                    if req.get('owner') == service.drag.owner:
                        service.drag.halt(reason='控制页面离开或撤销就绪')
                    value = {}
                elif op == 'close':
                    print(json.dumps({'ok': True, 'result': {}}), flush=True)
                    break
                else:
                    raise ValueError('未知操作')
                print(json.dumps({'ok': True, 'result': value}, ensure_ascii=True), flush=True)
            except Exception as e:
                print(json.dumps({'ok': False, 'error': str(e)}, ensure_ascii=True), flush=True)
    finally:
        service.close()
        guard.close()


if __name__ == '__main__':
    main()
