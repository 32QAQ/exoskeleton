"""OFFLINE REFERENCE ONLY. Failed hardware validation; never used by the console."""
import math
import struct
from protocol import integer, number

def decode_impedance(data):
    """Official classic MIT: little-endian 16/12/12/12/12 bit offset codes."""
    if len(data) != 8:
        raise ValueError('力位控制必须为 8 字节')
    p = data[0] | data[1] << 8
    v = data[2] | (data[3] & 15) << 8
    t = data[3] >> 4 | data[4] << 4
    kp = data[5] | (data[6] & 15) << 8
    kd = data[6] >> 4 | data[7] << 4
    return dict(position_deg=(p*.0001-3.2768)*360,
                velocity_rpm=(v*20/4095-10)*60, feedforward_nm=t*200/4095-100,
                kp=(kp*1600/4095-800)/math.tau, kd=(kd*400/4095-200)/math.tau)


def impedance_command(position_deg, velocity_rpm, feedforward_nm, kp, kd):
    """Units at API: degrees, rpm, Nm, Nm/rad, Nm*s/rad.

    Source: motor_can_h730/src/{convert,motor_control,hightorque_can}.
    Nonnegative gains use the nearest positive midpoint when zero is requested;
    the offset encoding cannot represent physical zero exactly.
    """
    position_deg = number(position_deg, -1179.648, 1179.612, '力位目标位置')
    velocity_rpm = number(velocity_rpm, -390, 390, '力位目标速度')
    feedforward_nm = number(feedforward_nm, -6, 6, '力位前馈力矩')
    kp = number(kp, 0, 800/math.tau, '刚度 Kp / N·m/rad')
    kd = number(kd, 0, 200/math.tau, '阻尼 Kd / N·m·s/rad')
    def encode(value, lo, hi, bits):
        return max(0, min((1 << bits)-1, int((value-lo)*((1 << bits)-1)/(hi-lo)+1e-9)))
    p = encode(position_deg/360, -3.2768, 3.2767, 16)
    v = encode(velocity_rpm/60, -10, 10, 12)
    t = encode(feedforward_nm, -100, 100, 12)
    k = max(2048, encode(kp*math.tau, -800, 800, 12))
    d = max(2048, encode(kd*math.tau, -200, 200, 12))
    data = bytes([p & 255, p >> 8, v & 255, (v >> 8) | ((t & 15) << 4),
                  t >> 4, k & 255, (k >> 8) | ((d & 15) << 4), d >> 4])
    return data, decode_impedance(data)


def impedance_payload(motor_id, data):
    integer(motor_id, 1, 126, '力位电机 ID（禁止广播）')
    values = decode_impedance(data)
    if values['kp'] < 0 or values['kd'] < 0 or abs(values['feedforward_nm']) > 6.05 or abs(values['velocity_rpm']) > 390.3:
        raise ValueError('力位参数超出允许范围')
    # bit18 = classic CAN MIT, bits17:16 = int16, bit15 = command.
    return struct.pack('<IBB', 0x58000 | motor_id, 12, 8) + data

