import pytest
import native_drag
from test_live_drag import rig
from test_free_drag import OWNER


class NativeStub:
    def __init__(self,interface,controls):
        self.events=[];self.closed=False;self.failure=False
        self.axes=[dict(id=c['id'],active=True,error=0,fault=0,phase=1,boost=False,
            position_deg=1.08,velocity_rpm=2.,torque_nm=.1,command=.1,age_ms=.2,tx_hz=229.,rx_hz=229.) for c in controls]
    def snapshot(self):
        if self.failure:raise RuntimeError('native stopped')
        return dict(backend='cpp-socketcan',target_hz=500,loop_hz=499.9,max_period_ms=2.4,
                    snapshot_age_ms=1.,axes=self.axes)
    def send(self,message):self.events.append(message)
    def stop(self,ident=None):
        self.events.append(('stop',ident))
        for a in self.axes:
            if ident is None or a['id']==ident:a['active']=False
    def close(self):self.closed=True


def begin(rig,monkeypatch):
    service,clock=rig;service.bridge(0).interface='can0'
    monkeypatch.setattr(native_drag,'NativeDrag',NativeStub)
    service.drag.start_follow(dict(owner=OWNER,targets=[dict(port=0,id=i) for i in [6,7,8,9]]))
    return service,clock,service.drag.native


def test_native_owns_control_and_python_only_consumes_telemetry(rig,monkeypatch):
    service,clock,native=begin(rig,monkeypatch);bridge=service.bridge(0);count=len(bridge.calls)
    for _ in range(20):clock.step();service.drag.tick()
    assert len(bridge.calls)==count and not bridge.motion_writes
    assert service.drag.active[(0,8)]['command']==.1
    assert service.drag.active[(0,8)]['motion_state']=='moving'
    assert service.drag.active[(0,8)]['period_ms']==round(1000/229,3)
    assert service.drag.snapshot()['realtime']['target_hz']==500
    service.drag.heartbeat(OWNER);assert native.events[-1]=='HEARTBEAT'
    service.drag.halt(0,9);assert native.events[-1]==('stop',9)
    assert (0,9) not in service.drag.active and len(service.drag.active)==3 and not native.closed
    service.drag.halt();assert native.closed and not service.drag.active


def test_native_confirmation_is_visible_without_stopping_session(rig,monkeypatch):
    service,clock,native=begin(rig,monkeypatch)
    axis=next(a for a in native.axes if a['id']==8)
    axis.update(phase=3,command=0.,boost=False)
    clock.step();service.drag.tick()
    current=service.drag.active[(0,8)]
    assert current['motion_state']=='confirming' and current['command']==0
    assert '100 ms' in current['phase']
    assert not native.closed and len(service.drag.active)==4
    axis.update(phase=1,command=.15)
    clock.step();service.drag.tick()
    assert current['command']==.15 and current['motion_state']=='moving'
    service.drag.halt()


def test_native_failure_and_expired_lease_release_all_axes(rig,monkeypatch):
    service,clock,native=begin(rig,monkeypatch)
    clock.step(1.3);service.drag.tick()
    assert native.closed and not service.drag.active
    assert ('stop',None) in native.events
    # A fresh session also cancels completely on a native process failure.
    clock.now=__import__('time').monotonic()
    for n in service.nodes.values():n['last_seen']=clock()
    service.drag.start_follow(dict(owner=OWNER,targets=[dict(port=0,id=8)]))
    failed=service.drag.native;failed.failure=True;clock.step();service.drag.tick()
    assert failed.closed and not service.drag.active
