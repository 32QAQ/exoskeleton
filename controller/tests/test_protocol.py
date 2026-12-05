import struct
import pytest
from protocol import FrameDecoder, crc8, decode_motor, integer, motor_payload, packet, unpack_can


def test_known_hardware_packets():
    assert packet(1).hex() == 'f701000079ff'
    decoder = FrameDecoder()
    frame = bytes.fromhex('f7010600d36f000000030006')
    assert decoder.feed(b'noise' + frame[:5]) == []
    assert decoder.feed(frame[5:]) == [(1, bytes.fromhex('000000030006'))]


def test_crc_error_resynchronizes_and_keeps_partial_frames():
    frame = bytes.fromhex('f7010600d36f000000030006')
    corrupt = bytearray(frame)
    corrupt[-1] ^= 1
    decoder = FrameDecoder()
    assert len(decoder.feed(corrupt + frame + frame[:4])) == 1
    assert decoder.bad_crc == 1
    assert len(decoder.feed(frame[4:])) == 1


def test_actual_3532_classic_reply_and_truncated_model():
    state = struct.pack('<IBB', 0x10100, 4, 8) + bytes.fromhex('0e00d4ec00000900')
    decoded = decode_motor(unpack_can(b'\x00\x00\x00' + state)[0])
    assert decoded['id'] == 1
    assert decoded['position_deg'] == pytest.approx(-176.688)
    assert decoded['velocity_rpm'] == 0
    assert decoded['torque_nm'] == .09
    model = decode_motor({'id': 1, 'type': 1, 'data': bytes.fromhex('0707333533325f30')})
    assert model['model'] == '3532_0'
    assert model['model_complete'] is False


def test_configuration_bytes_match_official_example():
    assert motor_payload(1, b'\x03\x03\x04\x02').hex() == '018001000c0403030402'
    assert motor_payload(2, b'\x03\x03\x03').hex() == '028001000c03030303'
    assert motor_payload(2, b'\x03\x03\x02').hex() == '028001000c03030302'


@pytest.mark.parametrize('data', [b'\x1c\x0e\x43\x00', b'\x03\x03\x01', b'\x19\x0e\x01\x00', b'\x03\x03\x04\x7f'])
def test_unbounded_modes_reboot_and_invalid_ids_are_blocked(data):
    with pytest.raises(ValueError):
        motor_payload(1, data)


def test_broadcast_cannot_change_configuration():
    for data in (b'\x03\x03\x04\x02', b'\x03\x03\x03', b'\x03\x03\x02'):
        with pytest.raises(ValueError):
            motor_payload(127, data)
    assert motor_payload(127, b'\x01\x0e')


@pytest.mark.parametrize('value', [True, False, 1.5, '2', 0, 127])
def test_strict_id_validation(value):
    with pytest.raises(ValueError):
        integer(value, 1, 126, 'ID')


def test_fd_and_outbound_frames_are_not_motor_feedback():
    data = b'\x00\x00\x00'
    data += struct.pack('<IBB', 0x10100, 6, 4) + b'\x04\x06\x06\x00'
    data += struct.pack('<IBB', 0x18001, 4, 2) + b'\x00\x04'
    assert unpack_can(data) == []
