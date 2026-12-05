"""RDK native SocketCAN backend for the existing S2 classic-CAN codec."""
import json
import os
import re
import select
import socket
import struct
import subprocess
import time
from protocol import decode_motor, integer, motor_payload

EFF = 0x80000000
RTR = 0x40000000
ERR = 0x20000000
FRAME = struct.Struct('=IB3x8s')
READS = (b'\x00\x04', b'\x00\x05', b'\x00\x07', b'\x00\x0e')


def interfaces():
    raw = json.loads(os.environ.get('HT_RDK_CAN_MAP', '{"0":"can0"}'))
    if not isinstance(raw, dict) or not raw:
        raise ValueError('HT_RDK_CAN_MAP must be a nonempty object')
    result = {}
    for key, value in raw.items():
        port = int(key)
        integer(port, 0, 6, 'CAN 通道')
        if str(port) != key or not isinstance(value, str) or not re.fullmatch(r'(?:v?can)[0-9]{1,3}', value):
            raise ValueError('Invalid CAN mapping')
        result[port] = value
    if len(set(result.values())) != len(result):
        raise ValueError('Each CAN interface must have one logical port')
    return result


def link_info(interface):
    result = subprocess.run(['ip', '-j', '-details', '-statistics', 'link', 'show', 'dev', interface],
                            capture_output=True, text=True, timeout=2, check=True)
    return json.loads(result.stdout)[0]


def validate_link(info):
    kind = info.get('linkinfo', {}).get('info_kind')
    data = info.get('linkinfo', {}).get('info_data', {})
    if 'UP' not in info.get('flags', []):
        raise RuntimeError('CAN 接口未启用；先运行部署目录中的 can-up.sh')
    if kind not in ('can', 'vcan'):
        raise RuntimeError('接口不是 SocketCAN')
    if kind == 'can':
        if data.get('bittiming', {}).get('bitrate') != 1000000 or info.get('mtu') != 16:
            raise RuntimeError('需要经典 CAN、1 Mbps；当前接口配置不匹配')
        if any(str(x).upper() in ('LOOPBACK', 'LISTEN-ONLY', 'FD') for x in data.get('ctrlmode', [])):
            raise RuntimeError('请关闭 CAN 回环、只听和 FD 模式')
        if data.get('state') != 'ERROR-ACTIVE':
            raise RuntimeError('CAN 控制器未处于 ERROR-ACTIVE 状态')
        if any(data.get('berr_counter', {}).values()):
            raise RuntimeError('CAN 存在错误计数，请检查接线并恢复总线后重连')


def recovery_settings(info):
    """Properties that a manual down/up must preserve, excluding live counters."""
    data = info.get('linkinfo', {}).get('info_data', {})
    return dict(kind=info.get('linkinfo', {}).get('info_kind'), mtu=info.get('mtu'),
                txqlen=info.get('txqlen'), bittiming=data.get('bittiming'),
                ctrlmode=sorted(data.get('ctrlmode', [])), restart_ms=data.get('restart_ms'))


def recover_link(interface):
    """Explicit reset only, called with the agent's ownership lock held.

    Preserve timing and history. Only bounded STOP frames may be sent here to
    retire residual controller counters; normal control gates stay unchanged.
    """
    if interface not in interfaces().values():
        raise ValueError('只允许恢复配置中映射的 CAN 接口')
    before = link_info(interface)
    settings = recovery_settings(before)
    if settings['kind'] not in ('can', 'vcan'):
        raise RuntimeError('拒绝重启非 CAN 接口')
    # Check configuration without requiring a healthy current controller state.
    probe = json.loads(json.dumps(before))
    probe['flags'] = list(set(probe.get('flags', [])) | {'UP'})
    if settings['kind'] == 'can':
        probe['linkinfo']['info_data'].update(state='ERROR-ACTIVE', berr_counter={'tx': 0, 'rx': 0})
    validate_link(probe)
    report = dict(interface=interface, before=before, interface_reset=False,
                  settings_preserved=False, probes=[])
    try:
        for state in ('down', 'up'):
            subprocess.run(['sudo', '-n', 'ip', 'link', 'set', 'dev', interface, state],
                           capture_output=True, text=True, timeout=3, check=True)
        report['interface_reset'] = True
        after = link_info(interface)
        report['after'] = after
        if recovery_settings(after) != settings:
            raise RuntimeError('CAN 接口重启后配置发生变化，请检查后重新连接')
        report['settings_preserved'] = True
        # On this M_CAN controller, down/up retains ECR. Successful STOP
        # transmissions can retire residual errors; never edit reported counters.
        if any(after.get('linkinfo', {}).get('info_data', {}).get('berr_counter', {}).values()):
            after = recover_residual_counters(interface, after, report)
        validate_link(after)
        report['after'] = after
        return report
    except Exception as error:
        detail = getattr(error, 'stderr', None) or str(error)
        failure = RuntimeError('CAN 接口恢复失败：' + str(detail).strip())
        failure.recovery = report
        raise failure from error


def recover_residual_counters(interface, current, report):
    """Explicit recovery only: up to 96 STOPs, strict progress, no motion writes."""
    settings = recovery_settings(current)
    sock = None
    watcher = SocketCANBridge.__new__(SocketCANBridge)
    watcher.bus = dict(fault=0, tx_errors=0, rx_errors=0)
    try:
        for _ in range(96):
            data = current.get('linkinfo', {}).get('info_data', {})
            counters = data.get('berr_counter', {})
            previous = {k: counters.get(k, 0) for k in ('tx', 'rx')}
            history = current.get('linkinfo', {}).get('info_xstats', {})
            # Only low, error-active residual counts qualify. Bus-off/passive
            # after reset or a changed configuration must never be probed.
            probe = json.loads(json.dumps(current))
            probe['linkinfo']['info_data']['berr_counter'] = {'tx': 0, 'rx': 0}
            validate_link(probe)
            if recovery_settings(current) != settings or max(previous.values()) >= 96:
                raise RuntimeError('CAN 配置变化或错误计数过高，已停止恢复探测')
            if not any(previous.values()): return current
            if sock is None:
                sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
                sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_ERR_FILTER, struct.pack('=I', 0x1fffffff))
                sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_RECV_OWN_MSGS, 0)
                sock.bind((interface,))
                sock.setblocking(False)
            sock.send(encode_frame(127, b'\x01\x0e'))
            end = time.monotonic() + .03
            while time.monotonic() < end:
                if not select.select([sock], [], [], max(0, end - time.monotonic()))[0]: break
                raw = sock.recv(FRAME.size)
                if len(raw) == FRAME.size: watcher.error_frame(raw)
            current = link_info(interface)
            report['after'] = current
            now = current.get('linkinfo', {}).get('info_data', {}).get('berr_counter', {})
            report['probes'].append(dict(before=previous, after=dict(now)))
            new_history = current.get('linkinfo', {}).get('info_xstats', {})
            new_errors = any(new_history.get(k, 0) > history.get(k, 0)
                             for k in ('bus_error', 'error_warning', 'error_passive', 'bus_off'))
            if watcher.bus['fault'] or new_errors or any(now.get(k, 0) > previous[k] for k in previous):
                raise RuntimeError('停止探测期间出现新的 CAN 错误，请检查供电、接线和终端')
            if sum(now.get(k, 0) for k in previous) >= sum(previous.values()):
                raise RuntimeError('停止探测后 CAN 错误计数未下降，请检查供电、接线和终端')
        raise RuntimeError('CAN 恢复探测次数已达上限')
    finally:
        if sock is not None: sock.close()


def encode_frame(motor_id, data, allow_control=False):
    payload = motor_payload(motor_id, data)  # Existing command/ID/range whitelist.
    if not allow_control and data not in READS + (b'\x01\x0e',):
        raise PermissionError('RDK 当前为读取模式，运动和配置写入尚未开启')
    ident, _, size = struct.unpack_from('<IBB', payload)
    return FRAME.pack(EFF | ident, size, data.ljust(8, b'\x00'))


def decode_frame(raw, motor_id):
    if len(raw) != FRAME.size:
        return None
    ident, size, data = FRAME.unpack(raw)
    if size > 8 or not ident & EFF or ident & (RTR | ERR):
        return None
    ident &= 0x1fffffff
    source = (ident >> 8) & 127
    # S2 reply: type=1, source in bits 8..14, destination host=0.
    if ident & ~0x17f00 or (ident >> 16) != 1 or not 1 <= source <= 126:
        return None
    if motor_id != 127 and source != motor_id:
        return None
    return decode_motor({'id': source, 'type': 1, 'data': data[:size]})


class SocketCANBridge:
    def __init__(self, port, interface=None, allow_control=None):
        self.port = integer(port, 0, 6, 'CAN 通道')
        mapping = interfaces()
        self.interface = interface or mapping.get(port)
        if not self.interface:
            raise ValueError('RDK 未映射该 CAN 通道')
        self.allow_control = (os.environ.get('HT_RDK_ALLOW_CONTROL') == '1'
                              if allow_control is None else allow_control)
        validate_link(link_info(self.interface))
        self.version = 'SocketCAN/' + self.interface
        self.bus = {'fault': 0, 'tx_errors': 0, 'rx_errors': 0}
        self.last_status = 0
        self.sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            # All extended replies to host 0; never receive our own requests.
            self.sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                                 struct.pack('=II', EFF | 0x10000, EFF | RTR | 0x1fff80ff))
            self.sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_ERR_FILTER, struct.pack('=I', 0x1fffffff))
            self.sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_RECV_OWN_MSGS, 0)
            self.sock.bind((self.interface,))
            self.sock.setblocking(False)
        except BaseException:
            self.sock.close()
            raise

    def error_frame(self, raw):
        ident, size, data = FRAME.unpack(raw)
        if not ident & ERR:
            return False
        fault = 0
        if ident & (0x1 | 0x8 | 0x10 | 0x20 | 0x40 | 0x80):
            fault = 3 if ident & 0x40 else 1
        if ident & 0x4:
            if data[1] & 0x30:
                fault = max(fault, 2)  # CAN_ERR_CRTL RX/TX_PASSIVE
            elif data[1] & 0x0f or data[1] == 0:
                fault = max(fault, 1)
        # Arbitration loss and recovery-to-active are informational. Never clear
        # a previously latched fault just because a recovery event arrives.
        self.bus['fault'] = max(self.bus['fault'], fault)
        if ident & 0x200 and size == 8:  # CAN_ERR_CNT
            self.bus['tx_errors'] = max(self.bus['tx_errors'], data[6])
            self.bus['rx_errors'] = max(self.bus['rx_errors'], data[7])
        return True

    def refresh_status(self):
        if time.monotonic() - self.last_status < .5:
            return
        self.last_status = time.monotonic()
        try:
            info = link_info(self.interface)
            data = info.get('linkinfo', {}).get('info_data', {})
            states = {'ERROR-ACTIVE': 0, 'ERROR-WARNING': 1, 'ERROR-PASSIVE': 2, 'BUS-OFF': 3}
            fault = 0 if info.get('linkinfo', {}).get('info_kind') == 'vcan' else states.get(data.get('state'), 3)
            if 'UP' not in info.get('flags', []):
                fault = 3
            self.bus['fault'] = max(self.bus['fault'], fault)
            for key, side in (('tx_errors', 'tx'), ('rx_errors', 'rx')):
                self.bus[key] = max(self.bus[key], data.get('berr_counter', {}).get(side, 0))
        except Exception:
            self.bus['fault'] = 3
            raise

    def query(self, motor_id, data, wait=.015):
        frame = encode_frame(motor_id, data, self.allow_control)
        self.refresh_status()
        # Flush stale replies, retaining errors. Bound this loop even on a busy bus.
        for _ in range(512):
            try:
                raw = self.sock.recv(FRAME.size)
                if len(raw) == FRAME.size:
                    self.error_frame(raw)
            except BlockingIOError:
                break
        else:
            raise RuntimeError('CAN 接收积压，已拒绝下发')
        if (self.bus['fault'] or self.bus['tx_errors'] or self.bus['rx_errors']) and data != b'\x01\x0e':
            raise RuntimeError('CAN 总线错误已锁存（状态 %d，TX %d / RX %d），请恢复总线后重连' %
                               (self.bus['fault'], self.bus['tx_errors'], self.bus['rx_errors']))
        try:
            self.sock.send(frame)
        except OSError:
            self.bus['fault'] = max(self.bus['fault'], 1)
            raise
        end = time.monotonic() + wait
        messages = []
        while time.monotonic() < end:
            if not select.select([self.sock], [], [], max(0, end-time.monotonic()))[0]:
                break
            raw = self.sock.recv(FRAME.size)
            if len(raw) != FRAME.size or self.error_frame(raw):
                continue
            message = decode_frame(raw, motor_id)
            if message:
                messages.append(message)
                # A unicast state read returns one complete frame. Do not wait
                # out 15 ms after receiving it; eight axes otherwise cost 120 ms.
                # Broadcast scans and multipart identity/config replies still
                # use their full collection window.
                if motor_id != 127 and data == b'\x00\x0e' and message.get('state'):
                    break
        return messages

    def close(self):
        self.sock.close()
