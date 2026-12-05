"""Controller-local bounded motion scheduler; never renewed by telemetry reads."""
import time
import math
from protocol import integer, number, motion_command
from impedance import parameters as impedance_parameters
from motor_profiles import profile_for


class MotionController:
    LEASE = 1.2
    MAX_ACTIVE = 12

    def __init__(self, service, clock=time.monotonic):
        self.service, self.clock = service, clock
        self.active = {}
        self.owner = None
        self.lease_until = 0
        self.events = []
        self.serial = 0
        self.last_cycle = 0
        self.period_ms = 0
        self.recent_runs = []

    def event(self, text, level='info', detail=None):
        self.serial += 1
        self.events.append(dict(seq=self.serial, time=time.time(), level=level, text=text, detail=detail))
        self.events = self.events[-40:]

    def heartbeat(self, owner):
        # An expired lease must never be resurrected by a delayed request.
        if self.active and self.clock() >= self.lease_until:
            self.halt(reason='控制页面心跳超时，已发送停止', level='error')
        if self.active and owner == self.owner:
            self.lease_until = self.clock() + self.LEASE
        return {'active': len(self.active), 'owned': bool(self.active and owner == self.owner)}

    def start(self, req):
        if getattr(getattr(self.service, 'game', None), 'active', {}):
            raise ValueError('请先在游戏中停止碰撞反馈，再启动其他控制')
        if self.service.drag.active:
            raise ValueError('请先停止减阻 demo，再启动其他控制模式')
        if req.get('ready') is not True:
            raise ValueError('请先确认运动空间和总线内 ID 唯一')
        owner = req.get('owner')
        if not isinstance(owner, str) or not 16 <= len(owner) <= 80:
            raise ValueError('控制页面会话无效')
        self.heartbeat(owner)
        if self.active and self.owner != owner:
            raise ValueError('另一页面正在控制电机；先停止后再接管')
        items = req.get('items')
        if not isinstance(items, list) or not 1 <= len(items) <= self.MAX_ACTIVE:
            raise ValueError('一次请选择 1–12 台电机')
        prepared, keys = [], set()
        # Validate every requested command before any motor is enabled.
        for item in items:
            port = integer(item.get('port'), 0, 6, 'CAN 通道')
            ident = integer(item.get('id'), 1, 126, '电机 ID')
            key = (port, ident)
            if key in keys:
                raise ValueError('同一电机不能重复出现在控制批次中')
            keys.add(key)
            node = self.service.nodes.get(key)
            if not node or self.clock() - node['last_seen'] > 1:
                raise ValueError('CAN%d / ID%d 不在线，请先扫描' % key)
            if key in self.active and self.active[key]['mode'] != item.get('mode'):
                raise ValueError('切换控制模式前请先停止该电机')
            profile = profile_for(node)
            if not profile:
                raise ValueError('CAN%d / ID%d 未匹配型号手册参数，暂不可启动' % key)
            duration = number(item.get('duration', 10), .5, 60, '运行时长')
            # Legacy requests with explicit limits remain custom. New requests
            # default to the per-model catalog; client-supplied profiles are ignored.
            policy = item.get('limit_policy', 'custom' if 'speed_limit' in item or 'torque_limit' in item else 'catalog')
            if policy not in ('catalog', 'custom'):
                raise ValueError('保护设置必须为型号手册默认或自定义')
            speed = profile['no_load_speed_rpm']
            torque = profile['stall_torque_nm']
            if policy == 'custom':
                speed = number(item.get('speed_limit'), .015, speed, '速度保护值（%s）' % profile['series'])
                torque = number(item.get('torque_limit'), .05, torque, '力矩保护值（%s）' % profile['series'])
            # Cumulative travel is telemetry only. Ignore legacy travel_limit
            # fields from already-open clients; no distance cap is applied.
            acceleration = number(item.get('acceleration', 2), .06, 30, '加速度')
            if item.get('mode') == 'torque':
                rated = profile['rated_torque_nm']
                number(item.get('target'), -rated, rated, '目标力矩（%s 额定）' % profile['series'])
            extra = {}
            if item.get('mode') == 'impedance':
                basis = item.get('position_reference', 'relative')
                if basis not in ('relative', 'absolute'):
                    raise ValueError('力位参考必须为启动位置偏移或绝对位置')
                if key in self.active and self.active[key]['position_reference'] != basis:
                    raise ValueError('切换力位参考方式前请先停止')
                target = number(item.get('target', 0), -1179.648, 1179.612, '力位目标/偏移')
                params = dict(velocity_rpm=item.get('velocity_rpm', 0), feedforward_nm=item.get('feedforward_nm', 0),
                              kp=item.get('kp', 1), kd=item.get('kd', .1))
                rated = profile['rated_torque_nm']
                number(params['feedforward_nm'], -rated, rated, '前馈力矩（型号额定）')
                # Validate all fields before any preflight I/O. Absolute target
                # for relative mode is resolved from a fresh stationary sample.
                effective_params = impedance_parameters(target, **params)
                payload = b''
                if abs(params['velocity_rpm']) > speed:
                    raise ValueError('力位目标速度超过速度保护值')
                output_limit = number(item.get('output_limit_nm', min(rated, torque)), .01, min(rated, torque), '力位输出限幅')
                extra = dict(position_reference=basis, impedance_requested=params,
                             impedance=effective_params, rated_torque_nm=rated, output_limit_nm=output_limit,
                             engine='controller_torque', commanded_torque_nm=0, limited=False)
                effective = target
            else:
                payload, effective = motion_command(item.get('mode'), item.get('target'), speed, acceleration)
            if item['mode'] == 'velocity' and abs(effective) > speed + .0076:
                raise ValueError('目标转速超过速度保护值')
            if item['mode'] == 'torque' and abs(effective) >= torque:
                raise ValueError('目标力矩必须小于力矩保护值')
            prepared.append(dict(port=port, id=ident, mode=item['mode'], target=effective,
                                 requested_target=item.get('target', 0), payload=payload, duration=duration,
                                 speed_limit=speed, torque_limit=torque,
                                 acceleration=acceleration, limit_policy=policy, profile_series=profile['series'], **extra))
        if len(set(self.active) | keys) > self.MAX_ACTIVE:
            raise ValueError('最多同时控制 12 台电机')
        all_modes = {k:c['mode'] for k,c in self.active.items()}
        all_modes.update({(c['port'],c['id']):c['mode'] for c in prepared})
        if 'impedance' in all_modes.values() and len(all_modes)>4:
            raise ValueError('主控力位环开启时最多同时运行 4 台，以控制反馈延迟')
        previously_active = set(self.active)
        try:
            for cmd in prepared:
                key = (cmd['port'], cmd['id'])
                bridge = self.service.bridge(cmd['port'])
                states = [m for m in bridge.query(cmd['id'], b'\x00\x0e', .015) if m.get('state')]
                self.service.update(cmd['port'], states)
                if len(states) != 1 or states[0]['fault']:
                    raise ValueError('CAN%d / ID%d 反馈缺失、不唯一或有故障' % key)
                if bridge.bus['fault'] or bridge.bus['tx_errors'] or bridge.bus['rx_errors']:
                    raise ValueError('总线有错误，请先恢复稳定通信')
                feedback = states[0]
                if key not in self.active and abs(feedback['velocity_rpm']) > .15:
                    raise ValueError('启动前电机必须静止')
                if abs(feedback['torque_nm']) >= cmd['torque_limit']:
                    raise ValueError('当前反馈力矩已超过保护值')
                prior = self.active.get(key, {})
                if cmd['mode'] == 'impedance':
                    cmd['anchor_position'] = prior.get('anchor_position', feedback['position_deg'])
                    target = cmd['requested_target'] + (cmd['anchor_position'] if cmd['position_reference'] == 'relative' else 0)
                    cmd['impedance'] = impedance_parameters(target, **cmd['impedance_requested'])
                    cmd['target'] = cmd['impedance']['position_deg']
                    if max(abs(cmd['target']), abs(feedback['position_deg'])) > 1170:
                        raise ValueError('力位位置接近反馈量程边界，请先停止并调整坐标')
                    predicted = self.impedance_torque(cmd, feedback)
                    if abs(predicted) > cmd['output_limit_nm']:
                        raise ValueError('力位初始合成力矩 %.3f N·m 超过输出限幅，请减小偏移、刚度或前馈' % predicted)
                    cmd.update(position_error_deg=cmd['target']-feedback['position_deg'], estimated_torque_nm=predicted)
                cmd.update(last_position=feedback['position_deg'], travel=prior.get('travel', 0), missing=0,
                           started=prior.get('started', self.clock()), deadline=self.clock()+cmd['duration'],
                           sample_count=0, max_speed_rpm=0, max_torque_nm=0, trace=[])
                self.tick()  # Keep already-running motors serviced during a batch preflight.
            # Preflight must not resurrect a control session that stopped meanwhile.
            if not previously_active.issubset(self.active):
                raise ValueError('预检期间控制已停止；请核对停止原因后重新启动')
        except Exception:
            # Existing motors keep their prior targets when validation fails.
            raise
        self.owner = owner
        self.lease_until = self.clock() + self.LEASE
        if not self.active:
            self.last_cycle = 0
        for cmd in prepared:
            self.active[(cmd['port'], cmd['id'])] = cmd
        self.event('已下发 %d 台电机的独立控制目标' % len(prepared))
        return {'message': '已启动/更新 %d 台电机，到时自动停止。' % len(prepared),
                'targets': [{k: c[k] for k in ('port', 'id', 'mode', 'target', 'duration')} for c in prepared]}

    def halt(self, port=None, ident=None, reason='用户停止', level='info', detail=None):
        keys = [k for k in self.active if (port is None or k[0] == port) and (ident is None or k[1] == ident)]
        # Remove all targets before I/O, so failed STOP delivery cannot restart them.
        for key in keys:
            cmd = self.active[key]
            record = {k: cmd[k] for k in ('port', 'id', 'mode', 'target', 'sample_count', 'max_speed_rpm', 'max_torque_nm', 'travel', 'trace', 'limit_policy', 'profile_series', 'speed_limit', 'torque_limit')}
            record.update(reason=reason, elapsed_s=round(self.clock()-cmd['started'], 4), detail=detail, time=time.time())
            if cmd['mode'] == 'impedance':
                record.update(impedance=cmd['impedance'], position_reference=cmd['position_reference'],
                              anchor_position=cmd['anchor_position'], position_error_deg=cmd['position_error_deg'],
                              engine=cmd['engine'], output_limit_nm=cmd['output_limit_nm'], commanded_torque_nm=cmd['commanded_torque_nm'])
            self.recent_runs.append(record)
            self.recent_runs = self.recent_runs[-12:]
            del self.active[key]
        errors = []
        for p, i in keys:
            for _ in range(2):
                try:
                    replies = self.service.bridge(p).query(i, b'\x01\x0e', .012)
                    self.service.update(p, replies)
                except Exception as e:
                    errors.append(str(e))
        if not self.active:
            self.owner = None
        if keys:
            self.event('%s：%s%s' % (reason, ', '.join('CAN%d/ID%d' % k for k in keys),
                                   '；停止发送异常，需现场确认' if errors else ''), 'error' if errors else level, detail)

    def tick(self):
        if not self.active:
            return
        now = self.clock()
        if now >= self.lease_until:
            self.halt(reason='控制页面心跳超时，已发送停止', level='error')
            return
        max_delay = .1 if any(c['mode']=='impedance' for c in self.active.values()) else .5
        if self.last_cycle and now-self.last_cycle > max_delay:
            self.halt(reason='主控调度延迟超过 %d ms，已发送停止' % (max_delay*1000), level='error')
            self.last_cycle = now
            return
        self.period_ms = round((now-self.last_cycle)*1000, 1) if self.last_cycle else 0
        self.last_cycle = now
        for key, cmd in list(self.active.items()):
            if key not in self.active:
                continue
            if self.clock() >= self.lease_until:
                self.halt(reason='控制页面心跳超时，已发送停止', level='error')
                break
            if self.clock() >= cmd['deadline']:
                self.halt(*key, reason='设定时长结束，已发送停止')
                continue
            bridge = self.service.bridge(key[0])
            try:
                if bridge.bus['fault'] or bridge.bus['tx_errors'] or bridge.bus['rx_errors']:
                    self.halt(port=key[0], reason='总线异常，已停止该通道控制', level='error')
                    continue
                if cmd['mode'] == 'impedance':
                    fresh = [m for m in bridge.query(key[1], b'\x00\x0e', .006) if m.get('state')]
                    self.service.update(key[0], fresh)
                    if len(fresh)!=1:
                        self.halt(*key, reason='力位环缺少新鲜且唯一的反馈，已发送停止', level='error')
                        continue
                    v=fresh[0]
                    if (v['fault'] or abs(v['velocity_rpm'])>cmd['speed_limit']+.15
                        or abs(v['torque_nm'])>cmd['torque_limit'] or abs(v['position_deg'])>1170):
                        self.halt(*key, reason='力位发送前反馈触发故障/速度/力矩/位置量程保护', level='error', detail=dict(feedback=v))
                        continue
                    if bridge.bus['fault'] or bridge.bus['tx_errors'] or bridge.bus['rx_errors']:
                        self.halt(port=key[0],reason='总线异常，已停止该通道控制',level='error')
                        continue
                    estimate=self.impedance_torque(cmd,v)
                    cap=math.floor(cmd['output_limit_nm']*100+1e-9)/100
                    target=max(-cap,min(cap,estimate))
                    cmd['payload'],cmd['commanded_torque_nm']=motion_command('torque',target)
                    cmd['limited']=abs(estimate)>cap
                replies = bridge.query(key[1], cmd['payload'], .006)
                self.service.update(key[0], replies)
                values = [m for m in replies if m.get('state')]
                if bridge.bus['fault'] or bridge.bus['tx_errors'] or bridge.bus['rx_errors']:
                    self.halt(port=key[0], reason='总线异常，已停止该通道控制', level='error')
                    continue
                if len(values) != 1:
                    cmd['missing'] += 1
                    if cmd['mode']=='impedance' or cmd['missing'] >= 3:
                        self.halt(*key, reason='力位输出反馈缺失或不唯一' if cmd['mode']=='impedance' else '连续 3 次反馈缺失或不唯一', level='error')
                    continue
                cmd['missing'] = 0
                value = values[0]
                cmd['sample_count'] += 1
                cmd['max_speed_rpm'] = max(cmd['max_speed_rpm'], abs(value['velocity_rpm']))
                cmd['max_torque_nm'] = max(cmd['max_torque_nm'], abs(value['torque_nm']))
                cmd['trace'].append(dict(t=round(self.clock()-cmd['started'], 4), commanded_torque_nm=cmd.get('commanded_torque_nm'), **value))
                cmd['trace'] = cmd['trace'][-12:]
                # int16 position wraps after 65536 counts; log distance only.
                delta = (value['position_deg']-cmd['last_position']+1179.648) % 2359.296 - 1179.648
                cmd['travel'] += abs(delta)
                cmd['last_position'] = value['position_deg']
                causes = []
                if cmd['mode'] == 'impedance':
                    cmd['position_error_deg'] = cmd['target']-value['position_deg']
                    cmd['estimated_torque_nm'] = self.impedance_torque(cmd, value)
                    # No speculative wrap to another turn: stop before an int16
                    # feedback rollover can mask a multi-turn position error.
                    if abs(value['position_deg']) > 1170:
                        causes.append('力位位置接近反馈量程边界')
                if value['fault']:
                    causes.append('电机故障码 %d' % value['fault'])
                if abs(value['velocity_rpm']) > cmd['speed_limit']+.15:
                    causes.append('速度超限：%.3f rpm > %.3f rpm' % (abs(value['velocity_rpm']), cmd['speed_limit']+.15))
                if abs(value['torque_nm']) > cmd['torque_limit']:
                    causes.append('力矩超限：%.2f N·m > %.2f N·m' % (abs(value['torque_nm']), cmd['torque_limit']))
                if causes:
                    self.halt(*key, reason='；'.join(causes), level='error',
                              detail=dict(feedback=value, bus=dict(bridge.bus), mode=cmd['mode'], target=cmd['target'],
                                          speed_limit=cmd['speed_limit'], torque_limit=cmd['torque_limit'],
                                          travel=cmd['travel']))
            except Exception as e:
                self.halt(port=key[0], reason='通信异常：'+str(e), level='error')

    def snapshot(self):
        return {'active': [dict({k: v for k, v in cmd.items() if k not in ('payload', 'started', 'deadline', 'last_position', 'trace')},
                           remaining_s=round(max(0, cmd['deadline']-self.clock()), 1))
                           for cmd in self.active.values()], 'events': list(self.events),
                'recent_runs': list(self.recent_runs), 'period_ms': self.period_ms, 'lease_ms': 1200}

    @staticmethod
    def impedance_torque(cmd, feedback):
        p = cmd['impedance']
        return (p['kp']*math.radians(p['position_deg']-feedback['position_deg'])
                + p['kd']*(p['velocity_rpm']-feedback['velocity_rpm'])*math.tau/60 + p['feedforward_nm'])
