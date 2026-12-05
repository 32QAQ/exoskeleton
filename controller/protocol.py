"""HighTorque v6 USB bridge and S2 classic CAN. No guessed register writes.

Sources: HighTorque-Robotics/hightorque_fdcan and motor_can_h730.
Motion commands are restricted to the documented int16 speed/position/torque modes.
"""
import struct
import time
import math


def number(value, low, high, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError('%s 必须是 %g–%g 之间的有限数值' % (name, low, high))
    return float(value)


def motion_command(mode, target, speed_limit=1, acceleration=2):
    """Official S2 units: .036 deg, .015 rpm, .06 rpm/s, .01 Nm."""
    if mode == 'velocity':
        target = number(target, -390, 390, '目标转速')
        speed_limit = number(speed_limit, .015, 390, '速度保护值')
        if abs(target) > speed_limit:
            raise ValueError('目标转速超过速度保护值')
        acceleration = number(acceleration, .06, 30, '加速度')
        ceiling = math.floor(speed_limit / .015 + 1e-9)
        raw = max(-ceiling, min(ceiling, round(target / .015)))
        return b'\x1e\x0e' + struct.pack('<hh', raw, round(acceleration / .06)), raw * .015
    if mode == 'position':
        target = number(target, -1179.648, 1179.612, '目标位置')
        speed_limit = number(speed_limit, .015, 390, '位置模式速度上限')
        acceleration = number(acceleration, .06, 30, '加速度')
        raw = round(target / .036)
        return b'\x20\x0e' + struct.pack('<hhh', raw, math.floor(speed_limit / .015 + 1e-9), round(acceleration / .06)), raw * .036
    if mode == 'torque':
        target = number(target, -6, 6, '目标力矩')
        raw = round(target * 100)
        return b'\x1b\x0e' + struct.pack('<h', raw), raw / 100
    raise ValueError('仅支持速度、位置和力矩控制')


def integer(value, low, high, name):
    if isinstance(value, bool) or not isinstance(value, int) or not low <= value <= high:
        raise ValueError('%s 必须是 %d–%d 的整数' % (name, low, high))
    return value


def crc8(data):
    crc = 255
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8C if crc & 1 else 0)
    return crc


def packet(command, data=b''):
    if command not in (1, 2, 3, 4, 10):
        raise ValueError('不允许的通信板指令')
    header = struct.pack('<BH', command, len(data))
    return b'\xf7' + header + bytes([crc8(header), crc8(data)]) + data


class FrameDecoder:
    def __init__(self):
        self.buffer = bytearray()
        self.bad_crc = 0

    def feed(self, data):
        self.buffer.extend(data)
        frames = []
        while len(self.buffer) >= 6:
            if self.buffer[0] != 247:
                del self.buffer[0]
                continue
            command, length = struct.unpack_from('<BH', self.buffer, 1)
            if length > 506 or crc8(self.buffer[1:4]) != self.buffer[4]:
                self.bad_crc += 1
                del self.buffer[0]
                continue
            if len(self.buffer) < 6 + length:
                break
            payload = bytes(self.buffer[6:6 + length])
            valid = crc8(payload) == self.buffer[5]
            del self.buffer[:6 + length]
            if valid:
                frames.append((command, payload))
            else:
                self.bad_crc += 1
        return frames


def unpack_can(payload):
    messages = []
    offset = 3  # bridge fault / tx errors / rx errors
    while offset + 6 <= len(payload):
        ident, flags, length = struct.unpack_from('<IBB', payload, offset)
        if length > 64 or offset + 6 + length > len(payload):
            break
        data = payload[offset + 6:offset + 6 + length]
        offset += 6 + length
        motor_id = (ident >> 8) & 127
        if ident & 0x8000 or not 1 <= motor_id <= 126 or not flags & 4:
            continue
        if flags & 2:  # this console deliberately uses classic CAN only
            continue
        messages.append({'id': motor_id, 'type': (ident >> 16) & 3,
                         'data': data, 'flags': flags})
    return messages


def decode_motor(message):
    data = message['data']
    result = {'id': message['id']}
    if not data:
        return result
    if data[0] == 14 and len(data) == 8 and message['type'] == 1:
        fault, pos, vel, torque = struct.unpack('<Bhhh', data[1:])
        result.update(fault=fault, position_deg=pos * .036, velocity_rpm=vel * .015,
                      torque_nm=torque / 100, pos_raw=pos, state=True)
    elif data[0] in (4, 5) and len(data) == 4:
        result['firmware' if data[0] == 4 else 'hardware'] = '%d.%d.%d' % (data[3], data[2], data[1])
    elif data[0] == 7 and len(data) >= 2:
        result['model'] = data[2:2 + data[1]].decode('ascii', errors='replace')
        result['model_complete'] = len(data) - 2 >= data[1]
    elif data[0] == 3 and len(data) >= 2:
        result['ack'] = data[1]
    return result


def motor_payload(motor_id, data):
    integer(motor_id, 1, 127, '电机 ID')
    reads = (b'\x00\x04', b'\x00\x05', b'\x00\x07', b'\x00\x0e')
    writes = (b'\x01\x0e', b'\x03\x03\x03', b'\x03\x03\x02')
    id_change = len(data) == 4 and data[:3] == b'\x03\x03\x04' and 1 <= data[3] <= 126
    motion = (len(data) == 4 and data[:2] == b'\x1b\x0e' or
              len(data) == 6 and data[:2] == b'\x1e\x0e' or
              len(data) == 8 and data[:2] == b'\x20\x0e')
    if motion:
        values = struct.unpack('<' + 'h' * ((len(data)-2)//2), data[2:])
        # Aggregate catalog envelope; MotionController enforces each model.
        if data[0] == 0x1b and abs(values[0]) > 600:
            raise ValueError('力矩超出调试范围')
        if data[0] == 0x1e and (abs(values[0]) > 26000 or not 1 <= values[1] <= 500):
            raise ValueError('速度/加速度超出调试范围')
        if data[0] == 0x20 and (not 1 <= values[1] <= 26000 or not 1 <= values[2] <= 500):
            raise ValueError('位置模式速度/加速度超出调试范围')
    if data not in reads + writes and not id_change and not motion:
        raise ValueError('指令不在查询与标定白名单中')
    if motor_id == 127 and data not in reads + (b'\x01\x0e',):
        raise ValueError('禁止广播配置或运动写入')
    return struct.pack('<IBB', 0x18000 | motor_id, 12, len(data)) + data


class Bridge:
    def __init__(self, port):
        import serial
        self.port = integer(port, 0, 6, 'CAN 通道')
        self.serial = serial.Serial('/dev/ttyACM%d' % port, 4000000, timeout=.002,
                                    write_timeout=.4, exclusive=True)
        self.decoder = FrameDecoder()
        self.bus = {'fault': -1, 'tx_errors': 0, 'rx_errors': 0}
        try:
            frames = self.request(1, wait=.06)
            versions = [tuple(reversed(p[3:6])) for c, p in frames if c == 1 and len(p) >= 6]
            if not versions or versions[0] < (6, 0, 0):
                raise RuntimeError('需要 v6 通信板，未读到兼容版本')
            self.version = '.'.join(map(str, versions[0]))
            for command, payload in ((2, b''), (4, b'\x01')):
                if not any(c == command and len(p) >= 4 and p[3] == 1
                           for c, p in self.request(command, payload, .06)):
                    raise RuntimeError('通信板初始化没有确认')
            # Official timings: 80 MHz clock, arbitration 1 Mbps, data 5 Mbps.
            # Classic CAN never uses the FD data phase.
            timings = struct.pack('<8H', 1, 15, 59, 20, 2, 2, 5, 2)
            if not any(c == 3 and len(p) >= 4 and p[3] == 1 for c, p in self.request(3, timings, .06)):
                raise RuntimeError('1 Mbps 位时序设置未确认')
            self.request(10, b'\x00', .03)
            self.request(10, b'\x00', .03)
        except BaseException:
            self.serial.close()
            raise

    def request(self, command, data=b'', wait=.015):
        # All access is serialized by the agent RPC loop. Clear old responses so
        # an old configuration ACK cannot confirm a later operation.
        self.serial.reset_input_buffer()
        self.decoder.buffer.clear()
        self.serial.write(packet(command, data))
        self.serial.flush()
        end = time.monotonic() + wait
        frames = []
        while time.monotonic() < end:
            frames.extend(self.decoder.feed(self.serial.read(512)))
        for _, payload in frames:
            if len(payload) >= 3:
                self.bus = {'fault': struct.unpack('b', payload[:1])[0],
                            'tx_errors': payload[1], 'rx_errors': payload[2]}
        return frames

    def query(self, motor_id, data, wait=.015):
        messages = []
        for command, payload in self.request(10, motor_payload(motor_id, data), wait):
            if command == 10:
                messages.extend(decode_motor(m) for m in unpack_can(payload)
                                if motor_id == 127 or m['id'] == motor_id)
        return messages

    def close(self):
        try:
            self.request(2, wait=.04)
            self.request(4, b'\x01', .04)
        finally:
            self.serial.close()

