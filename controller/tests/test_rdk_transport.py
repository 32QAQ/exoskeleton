import struct
import pytest
from rdk_transport import EFF, ERR, RTR, FRAME, encode_frame, decode_frame, interfaces, validate_link, SocketCANBridge


def reply(ident=0x10100, data=bytes.fromhex('0e00d4ec00000900')):
    return FRAME.pack(EFF | ident, len(data), data.ljust(8, b'\x00'))


def test_native_extended_query_matches_verified_bridge_encoding():
    assert encode_frame(1, b'\x00\x0e') == FRAME.pack(EFF | 0x18001, 2, b'\x00\x0e' + b'\x00'*6)
    result = decode_frame(reply(), 1)
    assert result['id'] == 1
    assert result['position_deg'] == pytest.approx(-176.688)
    assert result['torque_nm'] == .09


@pytest.mark.parametrize('raw', [reply(0x10200), reply(0x10101), reply(0x18100), reply(0x20100),
                               FRAME.pack(0x101, 8, bytes(8)),
                               FRAME.pack(EFF | RTR | 0x10100, 8, bytes(8)),
                               FRAME.pack(ERR | 0x40, 8, bytes(8)), b'bad'])
def test_wrong_id_destination_type_and_nondata_frames_are_ignored(raw):
    assert decode_frame(raw, 1) is None


@pytest.mark.parametrize('data', [b'\x1b\x0e\x01\x00', b'\x03\x03\x03', b'\x03\x03\x02', b'\x03\x03\x04\x02'])
def test_read_mode_blocks_motion_and_configuration(data):
    with pytest.raises(PermissionError):
        encode_frame(1, data)
    assert len(encode_frame(1, data, True)) == 16


def test_read_mode_allows_stop_but_control_still_rejects_broadcast():
    assert len(encode_frame(127, b'\x01\x0e')) == 16
    with pytest.raises(ValueError):
        encode_frame(127, b'\x1b\x0e\x01\x00', True)


def test_map_rejects_aliases_and_unintended_interfaces(monkeypatch):
    monkeypatch.setenv('HT_RDK_CAN_MAP', '{"0":"can0","1":"can0"}')
    with pytest.raises(ValueError): interfaces()
    monkeypatch.setenv('HT_RDK_CAN_MAP', '{"0":"eth0"}')
    with pytest.raises(ValueError): interfaces()
    monkeypatch.setenv('HT_RDK_CAN_MAP', '{"0":"can0"}')
    assert interfaces() == {0: 'can0'}


def test_link_must_be_up_classic_1mbps_and_healthy():
    info = {'flags':['UP'], 'mtu':16, 'linkinfo':{'info_kind':'can', 'info_data':{
        'state':'ERROR-ACTIVE', 'bittiming':{'bitrate':1000000}, 'berr_counter':{'tx':0,'rx':0}}}}
    validate_link(info)
    info['mtu'] = 72
    with pytest.raises(RuntimeError): validate_link(info)
    info['mtu'] = 16
    info['linkinfo']['info_data']['berr_counter']['tx'] = 8
    with pytest.raises(RuntimeError): validate_link(info)
    info['flags'] = []
    with pytest.raises(RuntimeError): validate_link(info)


def test_bus_off_and_error_counters_are_latched():
    bridge = SocketCANBridge.__new__(SocketCANBridge)
    bridge.bus = dict(fault=0, tx_errors=0, rx_errors=0)
    assert bridge.error_frame(FRAME.pack(ERR | 0x40 | 0x200, 8, b'\x00'*6 + bytes([255,127])))
    assert bridge.bus == dict(fault=3, tx_errors=255, rx_errors=127)
    bridge.error_frame(FRAME.pack(ERR | 0x100, 8, bytes(8)))
    assert bridge.bus['fault'] == 3


def test_arbitration_and_recovery_events_do_not_create_spurious_faults():
    bridge = SocketCANBridge.__new__(SocketCANBridge)
    bridge.bus = dict(fault=0, tx_errors=0, rx_errors=0)
    bridge.error_frame(FRAME.pack(ERR | 0x2, 8, bytes(8)))
    bridge.error_frame(FRAME.pack(ERR | 0x4 | 0x200, 8, bytes([0,0x40,0,0,0,0,0,0])))
    assert bridge.bus == dict(fault=0, tx_errors=0, rx_errors=0)
    bridge.error_frame(FRAME.pack(ERR | 0x88, 8, bytes([0,0,2,0,0,0,0,0])))
    assert bridge.bus['fault'] == 1


def test_unicast_state_returns_on_complete_reply_but_broadcast_keeps_collecting(monkeypatch):
    import rdk_transport as transport
    class FakeSocket:
        def __init__(self): self.sent = []; self.incoming = []
        def send(self, frame):
            self.sent.append(frame)
            self.incoming = [reply(0x10100), reply(0x10200)]
        def recv(self, size):
            if not self.incoming: raise BlockingIOError()
            return self.incoming.pop(0)
    bridge = SocketCANBridge.__new__(SocketCANBridge)
    bridge.allow_control = False
    bridge.bus = dict(fault=0, tx_errors=0, rx_errors=0)
    bridge.refresh_status = lambda: None
    bridge.sock = FakeSocket()
    selects = []
    def ready(read, write, error, timeout):
        selects.append(timeout)
        return (read if bridge.sock.incoming else [], [], [])
    monkeypatch.setattr(transport.select, 'select', ready)
    assert [m['id'] for m in bridge.query(1, b'\x00\x0e')] == [1]
    assert len(selects) == 1  # No second wait after the response arrived.
    selects.clear()
    assert [m['id'] for m in bridge.query(127, b'\x00\x0e')] == [1, 2]
    assert len(selects) == 3
