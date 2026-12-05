"""Explicit, isolated demo mode. It never creates an SSH connection."""
import math
import struct
import threading
import time
from agent import MotorService


class FakeBridge:
    def __init__(self, port):
        self.version = '6.0.3'
        self.bus = dict(fault=0, tx_errors=0, rx_errors=0)
        self.motors = {1: {'model': '4530_0' if port == 1 else '3532_0', 'offset': 0}}
        self.writes = []
        self.motion_writes = []

    def query(self, motor_id, data, wait=.015):
        ids = list(self.motors) if motor_id == 127 else [motor_id]
        replies = []
        for ident in ids:
            if ident not in self.motors:
                continue
            m = self.motors[ident]
            now = time.monotonic()
            elapsed = min(.1, now - m.get('time', now))
            m['time'] = now
            m.setdefault('position', 28.3)
            m.setdefault('velocity', 0)
            m.setdefault('torque', .08)
            if m.get('mode') == 'torque':
                # Illustrative inertia/damping, not a model of a real motor.
                m['velocity'] += (m['torque']-.03*m['velocity'])*elapsed*60/(math.tau*.03)
                m['position'] += m['velocity']*6*elapsed
            elif m.get('mode') == 'position':
                difference = m['target'] - (m['position'] - m['offset'])
                step = min(abs(difference), m['speed'] * 6 * elapsed)
                m['position'] += math.copysign(step, difference)
                m['velocity'] = math.copysign(m['speed'], difference) if abs(difference) > .02 else 0
            else:
                m['position'] += m['velocity'] * 6 * elapsed
            if data == b'\x01\x0e':
                m.update(mode='stop', velocity=0, torque=.08)
            motion = data[:2] in (b'\x1e\x0e', b'\x20\x0e', b'\x1b\x0e')
            if motion:
                self.motion_writes.append((ident, data))
                values = struct.unpack('<'+'h'*((len(data)-2)//2), data[2:])
                if data[0] == 0x1e:
                    m.update(mode='velocity', velocity=values[0]*.015, torque=.08)
                elif data[0] == 0x20:
                    m.update(mode='position', target=values[0]*.036, speed=values[1]*.015, torque=.08)
                else:
                    m.update(mode='torque', torque=values[0]/100)
            q = data[-1] if data[0] == 0 else None
            if q == 14 or data == b'\x01\x0e' or motion:
                replies.append(dict(id=ident, state=True, fault=0,
                                    position_deg=m['position'] - m['offset'], velocity_rpm=m['velocity'],
                                    torque_nm=m['torque'] + .005 * math.sin(now), pos_raw=round((m['position']-m['offset'])/.036)))
            elif q in (4, 5):
                replies.append({'id': ident, 'firmware' if q == 4 else 'hardware': '0.6.5' if q == 4 else '1.0.0'})
            elif q == 7:
                replies.append(dict(id=ident, model=m['model'], model_complete=False))
            elif data[:3] == b'\x03\x03\x04':
                self.writes.append(data)
                self.motors[data[3]] = self.motors.pop(ident)
                replies.append(dict(id=ident, ack=0))
            elif data == b'\x03\x03\x03':
                self.writes.append(data)
                m['offset'] = m['position']
                replies.append(dict(id=ident, ack=0))
            elif data == b'\x03\x03\x02':
                self.writes.append(data)
                replies.append(dict(id=ident, ack=0))
        return replies

    def close(self):
        pass



class Demo:
    def __init__(self):
        def factory(port):
            bridge = FakeBridge(port)
            bridge.motors.update({2: dict(model='3532_0', offset=0), 3: dict(model='5036_0', offset=0)})
            return bridge
        self.service = MotorService(factory)
        self.lock = threading.RLock()
        self.running = True
        self.thread = threading.Thread(target=self.worker, daemon=True)
        self.thread.start()

    def worker(self):
        while self.running:
            with self.lock:
                self.service.tick()
            time.sleep(.02)

    def close(self):
        self.running = False
        with self.lock:
            self.service.close()

    def rpc(self, req):
        with self.lock:
            return self.dispatch(req)

    def dispatch(self, req):
        op = req['op']
        if op == 'scan':
            return self.service.scan(req['port'], req.get('full', False))
        if op == 'poll':
            return self.service.poll()
        if op == 'snapshot':
            return self.service.snapshot()
        if op == 'configure':
            return self.service.configure(req['action'], req['port'], req['id'], req.get('isolated'), req.get('new_id'))
        if op == 'stop':
            return self.service.stop(req['port'], req.get('id'))
        if op == 'stop_all':
            return self.service.stop_all()
        if op == 'recover_can':
            result = self.service.recover_can(req['port'], lambda: {'simulation': True})
            result['message'] = '[演示] ' + result['message']
            return result
        if op == 'control':
            return self.service.motion.start(req)
        if op == 'drag_start':
            raise ValueError('普通演示电机不具有摩擦动力学，请使用离线摩擦测试')
        if op == 'drag_report':
            return self.service.drag.reports.get((req['port'], req['id']), {})
        if op == 'control_heartbeat':
            return self.service.motion.heartbeat(req.get('owner'))
        if op == 'control_release':
            if req.get('owner') == self.service.motion.owner:
                self.service.motion.halt(reason='控制页面离开或撤销就绪')
            return {}
        raise ValueError('Unknown demo operation')
