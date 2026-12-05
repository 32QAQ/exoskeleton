"""Exclusive, expiring game contact damping. Native CAN owns pulse timing.

Telemetry cannot renew the lease. A game never borrows another console owner.
"""
import copy
import math
import subprocess
import threading
import time
from pathlib import Path
from native_drag import NativeDrag

CAPS = {1: 1.2, 2: 1.2, 3: .4, 4: .12, 6: 1.2, 7: 1.2, 8: .4, 9: .12}
MODELS = {1: '5036', 2: '5036', 3: '4530', 4: '3532', 6: '5036', 7: '5036', 8: '4530', 9: '3532'}


def finite(value, low, high):
    if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError('游戏反馈数值越界')
    return value


class NativeGame(NativeDrag):
    def __init__(self, interface, targets):
        path = Path(__file__).parent / 'native/game_rt'
        if not path.is_file():
            raise RuntimeError('缺少板端 game_rt，请先部署游戏碰撞程序')
        self.latest = None
        self.received = 0.
        self.errors = []
        self.closed = False
        self.hz = 250
        self.process = subprocess.Popen([str(path), interface, str(self.hz)], stdin=subprocess.PIPE,
                                        stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                        text=True, encoding='utf-8', bufsize=1)
        threading.Thread(target=self._read, daemon=True).start()
        threading.Thread(target=self._errors, daemon=True).start()
        try:
            for t in targets:
                ident = t['id']
                speed, torque = (80, 6) if MODELS[ident] == '5036' else (120, 2) if MODELS[ident] == '4530' else (120, .3)
                self.send('AXIS %d %.6f %g %g' % (ident, t['cap'], speed, torque))
            self.send('START')
            until = time.monotonic() + .3
            while time.monotonic() < until:
                if self.latest and all(a['active'] and a['rx'] > 0 for a in self.latest['axes']):
                    return
                if self.process.poll() is not None:
                    break
                time.sleep(.003)
            raise RuntimeError('板端碰撞执行器未获得全部电机新反馈')
        except BaseException:
            self.close()
            raise


class GameFeedback:
    LEASE = .5

    def __init__(self, service, clock=time.monotonic, wall=time.time, native_factory=NativeGame):
        self.service, self.clock, self.wall, self.native_factory = service, clock, wall, native_factory
        self.active = {}
        self.native = None
        self.owner = None
        self.lease_until = 0.
        self.seq = -1
        self.last_event = -1
        self.last_result = None
        self.realtime = None
        self.pulse_count = 0

    def deadline(self, request):
        # Absolute RDK timestamp comes from a previously read RDK state.
        # Delayed SSH/HTTP requests expire before they can actuate anything.
        until = finite(request.get('expires_at'), 0, 1e12)
        if not 0 < until - self.wall() <= .4:
            raise ValueError('游戏控制请求已过期')

    def start(self, request):
        self.deadline(request)
        owner = request.get('owner')
        if not isinstance(owner, str) or not 16 <= len(owner) <= 80:
            raise ValueError('游戏会话无效')
        self.tick()
        if self.active or self.service.motion.active or self.service.drag.active:
            raise ValueError('已有电机控制任务，请先在其所属页面停止；游戏不会抢占')
        targets = request.get('targets')
        if not isinstance(targets, list) or not 1 <= len(targets) <= 8:
            raise ValueError('请选择有效游戏电机')
        prepared = {}
        for t in targets:
            if not isinstance(t, dict) or type(t.get('id')) is not int or t['id'] not in CAPS or type(t.get('port')) is not int or t.get('port') != 0:
                raise ValueError('不支持的游戏电机映射')
            key = (0, t['id'])
            if key in prepared:
                raise ValueError('游戏电机重复')
            cap = finite(t.get('cap'), 0, CAPS[t['id']])
            node = self.service.nodes.get(key)
            if not node or self.clock() - node.get('last_seen', 0) > .2 or node.get('fault') != 0:
                raise ValueError('电机反馈未就绪')
            if not str(node.get('model', '')).startswith(MODELS[t['id']] + '_'):
                raise ValueError('电机型号与游戏映射不符')
            prepared[key] = dict(port=0, id=t['id'], cap=cap)
        bridge = self.service.bridge(0)
        if not hasattr(bridge, 'interface') or any(bridge.bus.get(k, 1) for k in ('fault', 'tx_errors', 'rx_errors')):
            raise ValueError('游戏反馈需要正常的 RDK SocketCAN')
        self.native = self.native_factory(bridge.interface, list(prepared.values()))
        self.active, self.owner, self.seq, self.last_event = prepared, owner, -1, -1
        self.lease_until = self.clock() + self.LEASE
        self.last_result = dict(reason='游戏反馈就绪；等待碰撞', time=self.wall())
        return self.snapshot()

    def frame(self, request):
        self.deadline(request)
        self.tick()
        if not self.active or request.get('owner') != self.owner:
            raise ValueError('游戏反馈未就绪或控制权已失效，请重新启用')
        seq = request.get('seq')
        if type(seq) is not int or seq <= self.seq:
            raise ValueError('重复游戏控制帧')
        events = request.get('events', [])
        if not isinstance(events, list) or len(events) > 4:
            raise ValueError('碰撞事件无效')
        commands, event_seq = [], self.last_event
        for event in events:
            if not isinstance(event, dict) or type(event.get('id')) is not int or event['id'] <= event_seq:
                raise ValueError('重复碰撞事件')
            hand = event.get('hand')
            if hand not in ('left', 'right'):
                raise ValueError('碰撞必须指定实际接触的一侧')
            strength = finite(event.get('strength'), 0, 1)
            duration = finite(event.get('duration_ms'), 20, 180)
            ids = range(1, 5) if hand == 'left' else range(6, 10)
            for ident in ids:
                t = self.active.get((0, ident))
                if t and t['cap'] > 0 and strength > 0:
                    commands.append('PULSE %d %.6f %.3f' % (ident, strength, duration))
            event_seq = event['id']
        # Validate the whole batch before changing either lease or output.
        self.native.send('HEARTBEAT')
        for command in commands:
            self.native.send(command)
        self.seq, self.last_event = seq, event_seq
        self.lease_until = self.clock() + self.LEASE
        self.pulse_count += len(events)
        return dict(owned=True, pulse_count=self.pulse_count)

    def release(self, owner):
        if self.owner == owner:
            self.halt(reason='游戏暂停或关闭反馈')
        return dict(owned=False)

    def tick(self):
        if not self.active:
            return
        if self.clock() >= self.lease_until:
            self.halt(reason='游戏心跳超过 500 ms，已撤力')
            return
        try:
            data = self.native.snapshot()
            self.realtime = data
            if data.get('bus_error') or any(not a['active'] or a['fault'] or a['age_ms'] > 100 for a in data['axes']):
                raise RuntimeError('板端电机反馈、周期或 CAN 故障，已撤力')
            for a in data['axes']:
                key = (0, a['id'])
                self.service.update(0, [dict(id=a['id'], state=True, fault=a['fault'],
                    position_deg=a['position_deg'], velocity_rpm=a['velocity_rpm'], torque_nm=a['torque_nm'])])
                self.service.nodes[key]['last_seen'] = self.clock() - (a['age_ms'] + data['snapshot_age_ms']) / 1000
        except Exception as error:
            self.halt(reason=str(error))

    def halt(self, reason='游戏停止'):
        native, self.native = self.native, None
        self.active, self.owner = {}, None
        if native:
            try:
                native.stop()
            except Exception as error:
                reason += '；停止确认异常：' + str(error)
            finally:
                native.close()
            self.last_result = dict(reason=reason, time=self.wall())

    def snapshot(self):
        return dict(available=True, mode='collision_damping', owner=self.owner,
                    active=list(self.active.values()), lease_ms=500, max_pulse_ms=180,
                    pulse_count=self.pulse_count, last_result=copy.deepcopy(self.last_result),
                    realtime=copy.deepcopy(self.realtime))
