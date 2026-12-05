"""Native output verification, opt-in and strictly virtual CAN only."""
import os
import socket
import struct
import threading
import time
import pytest
from rdk_transport import link_info
from game_feedback import NativeGame

pytestmark=pytest.mark.skipif(not os.environ.get('HT_GAME_VCAN'),reason='dedicated virtual game CAN required')
FRAME=struct.Struct('=IB3x8s')
EFF=0x80000000


@pytest.fixture
def bus(monkeypatch):
    interface=os.environ['HT_GAME_VCAN']
    assert link_info(interface)['linkinfo']['info_kind']=='vcan', 'Refuse physical CAN'
    monkeypatch.setenv('HT_RDK_ALLOW_CONTROL','1')
    sock=socket.socket(socket.PF_CAN,socket.SOCK_RAW,socket.CAN_RAW);sock.bind((interface,));sock.settimeout(.02)
    done=threading.Event();values=dict(rpm=15.,fault=0,respond=True);commands=[];errors=[]
    def loop():
        try:
            while not done.is_set():
                try:raw=sock.recv(16)
                except socket.timeout:continue
                ident,size,data=FRAME.unpack(raw)
                if ident&0x1fffff80!=0x18000 or not ident&EFF:continue
                ident&=127
                if ident not in (1,6,9):continue
                if data[0] in (1,0x1b):commands.append((time.monotonic(),ident,data[0],struct.unpack('<h',data[2:4])[0]/100))
                if not values['respond']:continue
                payload=b'\x0e'+struct.pack('<Bhhh',values['fault'],0,round(values['rpm']/.015),0)
                sock.send(FRAME.pack(EFF|0x10000|(ident<<8),8,payload))
        except BaseException as e:errors.append(e)
    thread=threading.Thread(target=loop,daemon=True);thread.start()
    native=None
    try:
        native=NativeGame(interface,[dict(id=1,cap=.25),dict(id=6,cap=.25),dict(id=9,cap=0)])
        yield native,values,commands
    finally:
        if native:native.close()
        done.set();thread.join(1);sock.close();assert not errors


def test_native_idle_hit_reversal_expiry_and_lost_host(bus):
    native,values,commands=bus
    assert not any(c[2]==0x1b for c in commands)
    native.send('HEARTBEAT');native.send('PULSE 6 1 180');native.send('PULSE 9 1 180')
    time.sleep(.065)
    assert any(c[1]==6 and c[2]==0x1b and c[3]<0 for c in commands)
    assert all(-.25<=c[3]<=0 for c in commands if c[2]==0x1b)
    assert not any(c[1]==1 and c[2]==0x1b for c in commands)
    assert all(c[3]==0 for c in commands if c[1]==9)
    values['rpm']=-15.;reverse=time.monotonic();time.sleep(.065)
    assert any(c[0]>reverse+.02 and c[3]>0 for c in commands if c[1]==6 and c[2]==0x1b)
    assert all(c[3]>=0 for c in commands if c[0]>reverse+.02 and c[2]==0x1b)
    time.sleep(.10);expired=time.monotonic();time.sleep(.04)
    assert not any(c[0]>expired and c[2]==0x1b for c in commands)
    time.sleep(.3)
    assert all(not a['active'] for a in native.snapshot()['axes'])
    native.send('HEARTBEAT');native.send('PULSE 6 1 180');count=len(commands);time.sleep(.05)
    assert not any(c[2]==0x1b for c in commands[count:])


@pytest.mark.parametrize('fault',['fault','respond'])
def test_native_motor_fault_or_missing_feedback_stops_all_axes(bus,fault):
    native,values,commands=bus
    native.send('PULSE 6 1 180');time.sleep(.04)
    values[fault]=1 if fault=='fault' else False
    time.sleep(.06)
    assert all(not a['active'] for a in native.snapshot()['axes'])
