"""Illustrative plant with idealized internal servo; never opens CAN.

This verifies the host state machine, not actual motor firmware dynamics.
"""
import json
import math
import struct
import sys
import time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from agent import MotorService
from free_drag import DragController


class Clock:
    def __init__(self): self.now = time.monotonic()
    def __call__(self): return self.now


def simulate(inertia=.003, static_friction=None):
    clock = Clock()
    class Plant:
        def __init__(self, port):
            self.version = 'offline-physical-plant'
            self.bus = dict(fault=0, tx_errors=0, rx_errors=0)
            self.last, self.velocity, self.position, self.torque = clock(), 0., 0., 0.
            self.servo = None
            self.integral = 0.
            self.setpoint = 0.
        def close(self): pass
        def query(self, ident, data, wait=.015):
            elapsed = clock() - self.last
            self.last = clock()
            steps = max(1, math.ceil(elapsed/.001))
            dt = elapsed/steps
            for _ in range(steps):
                if self.servo:
                    speed, accel = self.servo
                    self.setpoint += max(-accel*dt, min(accel*dt, speed-self.setpoint))
                    error = self.setpoint-self.velocity
                    cap = .18  # Illustrative plant actuator, not a host-commanded limit.
                    self.integral = max(-cap, min(cap, self.integral+error*8*dt))
                    self.torque = max(-cap, min(cap, error*2+self.integral))
                fc = .035 if self.velocity >= 0 else .045
                if abs(self.velocity) < .0005 and abs(self.torque) < (static_friction or fc+.005):
                    self.velocity = 0
                else:
                    friction = math.copysign(fc, self.velocity if abs(self.velocity) > .0005 else self.torque)
                    new = self.velocity + (self.torque-friction-.02*self.velocity)/inertia*dt
                    self.velocity = 0 if new*self.velocity < 0 and abs(self.torque) < fc else new
                self.position += self.velocity*dt*180/math.pi
            if data[:2] == b'\x1e\x0e':
                vel, accel = struct.unpack('<hh', data[2:])
                self.servo = (vel*.015*math.pi/30, accel*.06*math.pi/30)
            if data[:2] == b'\x1b\x0e':
                self.torque = struct.unpack('<h', data[2:])[0]/100
                self.servo, self.integral, self.setpoint = None, 0., 0.
            if data == b'\x01\x0e': self.torque, self.servo, self.integral, self.setpoint = 0, None, 0., 0.
            if data == b'\x00\x04': return [dict(id=1, firmware='0.6.6')]
            if data == b'\x00\x05': return [dict(id=1, hardware='offline')]
            if data == b'\x00\x07': return [dict(id=1, model='3532_0')]
            return [dict(id=1, state=True, fault=0, position_deg=round(self.position/.036)*.036,
                         velocity_rpm=round(self.velocity*30/math.pi/.015)*.015, torque_nm=round(self.torque*100)/100)]
    service = MotorService(Plant)
    service.scan(0)
    service.drag = DragController(service, clock=clock)
    service.drag.start(dict(port=0, id=1, kind='calibrate', ready=True, unloaded=True, owner='offline-plant-owner'))
    for _ in range(2401):
        clock.now += .025
        service.drag.heartbeat('offline-plant-owner')
        service.drag.tick()
        if not service.drag.active: break
    report = service.drag.reports.get((0, 1), {})
    return report


if __name__ == '__main__':
    results = []
    for inertia in (.003, .006, .01):
        report = simulate(inertia)
        path = Path(__file__).with_name('free-drag-plant-%s.json' % inertia)
        path.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
        results.append(dict(inertia=inertia, completed=report.get('completed'), reason=report.get('reason'), model=report.get('model')))
    print(json.dumps(results, ensure_ascii=False))
