"""Opt-in Linux integration, only on a dedicated virtual CAN interface."""
import os
import socket
import struct
import threading
import time
import json
import pytest
from rdk_transport import FRAME, EFF, SocketCANBridge, link_info
from rdk_local import Local
from simulator import FakeBridge

pytestmark = pytest.mark.skipif(not os.environ.get('HT_RDK_VCAN'), reason='dedicated Linux vcan required')


@pytest.fixture
def peer(monkeypatch):
    interface = os.environ['HT_RDK_VCAN']
    assert link_info(interface)['linkinfo']['info_kind'] == 'vcan', 'Never run this simulator on real CAN'
    monkeypatch.setenv('HT_RDK_CAN_MAP', json.dumps({'0': interface}))
    sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    sock.bind((interface,))
    sock.settimeout(.05)
    fake = FakeBridge(0)
    fake.motors[2] = dict(model='5036_0', offset=0)
    done = threading.Event()
    errors = []
    def loop():
        try:
            while not done.is_set():
                try: raw = sock.recv(16)
                except socket.timeout: continue
                ident, size, data = FRAME.unpack(raw)
                if ident & 0x1fffff80 != 0x18000 or not ident & EFF: continue
                target = ident & 127
                for m in fake.query(target, data[:size]):
                    if m.get('state'):
                        payload = b'\x0e' + struct.pack('<Bhhh', m['fault'], round(m['position_deg']/.036),
                                                     round(m['velocity_rpm']/.015), round(m['torque_nm']*100))
                    elif 'model' in m: payload = b'\x07\x07' + m['model'].encode()[:6]
                    elif 'firmware' in m: payload = b'\x04\x05\x06\x00'
                    elif 'hardware' in m: payload = b'\x05\x00\x00\x01'
                    elif 'ack' in m: payload = bytes([3, m['ack']])
                    else: continue
                    sock.send(FRAME.pack(EFF | 0x10000 | (m['id'] << 8), len(payload), payload.ljust(8,b'\x00')))
        except BaseException as e: errors.append(e)
    thread = threading.Thread(target=loop)
    thread.start()
    try: yield fake
    finally:
        done.set(); thread.join(timeout=2); sock.close()
        assert not thread.is_alive()
        assert not errors


def test_real_linux_socket_extended_frames_scan_and_read_gate(peer, monkeypatch):
    monkeypatch.setenv('HT_RDK_ALLOW_CONTROL', '0')
    local = Local()
    try:
        assert local.info['ports'] == [0]
        assert local.info['allow_control'] is False
        assert local.rpc({'op':'scan','port':0})['found'] == [1,2]
        snap = local.rpc({'op':'poll'})
        assert len(snap['nodes']) == 2
        assert all(n['fault'] == 0 for n in snap['nodes'])
        with pytest.raises(RuntimeError, match='读取模式'):
            local.rpc({'op':'configure','port':0,'id':1,'isolated':True,'action':'zero'})
        with pytest.raises(RuntimeError, match='读取模式'):
            local.rpc({'op':'control','ready':True})
        assert not peer.writes and not peer.motion_writes
    finally: local.close()


def test_native_control_agent_stops_on_expired_browser_lease(peer, monkeypatch):
    monkeypatch.setenv('HT_RDK_ALLOW_CONTROL', '1')
    local = Local()
    try:
        local.rpc({'op':'scan','port':0})
        items=[dict(port=0,id=i,mode='velocity',target=1,duration=5,limit_policy='custom',
                    speed_limit=5,torque_limit=.5,travel_limit=30,acceleration=2) for i in (1,2)]
        local.rpc({'op':'control','owner':'rdk-vcan-test-owner','ready':True,'items':items})
        assert len(local.rpc({'op':'poll'})['motion']['active']) == 2
        deadline=time.monotonic()+2.5
        while time.monotonic()<deadline:
            time.sleep(.1)
            snap=local.rpc({'op':'poll'})
            if not snap['motion']['active']: break
        assert not snap['motion']['active']
        assert peer.motion_writes
        assert all(m['velocity'] == 0 for m in peer.motors.values())
    finally: local.close()


def test_impedance_runs_only_in_virtual_can_and_stops_at_duration(peer, monkeypatch):
    monkeypatch.setenv('HT_RDK_ALLOW_CONTROL', '1')
    local=Local()
    try:
        local.rpc({'op':'scan','port':0})
        item=dict(port=0,id=1,mode='impedance',target=0,position_reference='relative',kp=.5,kd=.05,
                  velocity_rpm=0,feedforward_nm=0,duration=.5,limit_policy='custom',
                  speed_limit=5,torque_limit=.5,torque_cap=.2,travel_limit=30)
        local.rpc({'op':'control','owner':'rdk-vcan-impedance','ready':True,'items':[item]})
        deadline=time.monotonic()+2
        while time.monotonic()<deadline:
            time.sleep(.08)
            local.rpc({'op':'control_heartbeat','owner':'rdk-vcan-impedance'})
            snap=local.rpc({'op':'poll'})
            if not snap['motion']['active']: break
        assert not snap['motion']['active']
        assert any(data[:2] == b'\x1b\x0e' for _,data in peer.motion_writes)
        assert peer.motors[1]['velocity'] == 0
        assert any('到时' in e['text'] or '时长' in e['text'] for e in snap['motion']['events'])
    finally: local.close()
