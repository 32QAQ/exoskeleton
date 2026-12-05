import copy
import types
import pytest
from game_feedback import GameFeedback, CAPS


class Native:
    def __init__(self, interface, targets):
        self.commands = []
        self.closed = False
        self.data = dict(bus_error=0, snapshot_age_ms=0, axes=[dict(id=t['id'], active=True,
            fault=0, age_ms=1, position_deg=0, velocity_rpm=0, torque_nm=0, command=0) for t in targets])
    def send(self, line): self.commands.append(line)
    def snapshot(self): return copy.deepcopy(self.data)
    def stop(self): self.commands.append('STOPALL')
    def close(self): self.closed = True


@pytest.fixture
def game():
    clock = [100.]
    s = types.SimpleNamespace(nodes={}, motion=types.SimpleNamespace(active={}), drag=types.SimpleNamespace(active={}))
    for ident in CAPS:
        model = '5036_0' if ident in (1,2,6,7) else '4530_0' if ident in (3,8) else '3532_0'
        s.nodes[(0, ident)] = dict(last_seen=100., model=model, fault=0)
    s.bridge = lambda p: types.SimpleNamespace(interface='vcan_test_only', bus=dict(fault=0,tx_errors=0,rx_errors=0))
    s.update = lambda p, values: None
    g = GameFeedback(s, lambda:clock[0], lambda:clock[0], Native)
    req = dict(owner='isolated-test-owner', expires_at=100.3, targets=[dict(port=0,id=i,cap=min(CAPS[i],.25)) for i in CAPS])
    return g, s, clock, req


def test_exclusive_owner_and_validated_batch_before_any_write(game):
    g,s,clock,req=game
    s.drag.active[(0,1)]={}
    with pytest.raises(ValueError,match='已有'): g.start(req)
    assert g.native is None
    s.drag.active={}
    invalid=copy.deepcopy(req);invalid['targets'][-1]['cap']=.13
    with pytest.raises(ValueError): g.start(invalid)
    assert g.native is None
    g.start(req);assert len(g.active)==8 and not g.native.commands
    with pytest.raises(ValueError,match='已有'): g.start(req)


@pytest.mark.parametrize('value', [-1, float('nan'), float('inf'), '0.1', True, 100])
def test_invalid_caps(game,value):
    g,s,clock,req=game;req['targets'][0]['cap']=value
    with pytest.raises(ValueError):g.start(req)
    assert not g.active and g.native is None


def test_hand_routing_zero_cap_duplicates_deadlines_and_release(game):
    g,s,clock,req=game;req['targets'][0]['cap']=0;g.start(req);native=g.native
    frame=dict(owner=req['owner'],expires_at=100.3,seq=1,events=[dict(id=1,hand='left',strength=.5,duration_ms=160)])
    g.frame(frame);assert native.commands==['HEARTBEAT','PULSE 2 0.500000 160.000','PULSE 3 0.500000 160.000','PULSE 4 0.500000 160.000']
    before=list(native.commands)
    with pytest.raises(ValueError,match='重复'):g.frame(frame)
    frame['seq']=2
    with pytest.raises(ValueError,match='重复'):g.frame(frame)
    frame['events']=[dict(id=2,hand='both',strength=.5,duration_ms=160)]
    with pytest.raises(ValueError):g.frame(frame)
    assert native.commands==before
    g.release('another-owner');assert g.active
    clock[0]=100.51
    frame['expires_at']=100.8;frame['events']=[]
    with pytest.raises(ValueError,match='失效'):g.frame(frame)
    assert not g.active and native.closed and native.commands[-1]=='STOPALL'


def test_expired_control_does_not_actuate_and_native_fault_stops_every_axis(game):
    g,s,clock,req=game;req['expires_at']=99
    with pytest.raises(ValueError,match='过期'):g.start(req)
    req['expires_at']=100.2;g.start(req);native=g.native
    native.data['axes'][3]['active']=False;g.tick()
    assert not g.active and native.closed


def test_existing_motion_and_drag_cannot_start_while_game_owns_motors(tmp_path):
    from agent import MotorService
    from simulator import FakeBridge
    s=MotorService(FakeBridge,tmp_path);s.game.active={(0,1):{}}
    try:
        with pytest.raises(ValueError,match='游戏'):s.motion.start({})
        with pytest.raises(ValueError,match='游戏'):s.drag.start({})
        with pytest.raises(RuntimeError):s.scan(0)
        with pytest.raises(RuntimeError):s._configure('zero',0,1)
    finally:s.game.active={};s.close()
