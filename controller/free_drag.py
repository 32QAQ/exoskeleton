"""No-gravity, low-speed friction identification and partial drag compensation.

Manual assistance uses encoder position and velocity, not torque feedback direction.
Identification is valid only unloaded, with no hand applied during the sweep.
"""
import copy
import json
import math
import statistics
import time
from collections import deque
from pathlib import Path
from protocol import integer, number, motion_command
from motor_profiles import profile_for
from drag_presets import preset_for

SPEEDS = (.75, -.75, 1.5, -1.5)
CAL_TORQUE = .18
CAL_SPEED = 4.0
CAL_EXCURSION = 20.0
ASSIST_CAP = .12
BREAKAWAY_CAP = .30


def manual_profile(node):
    """Software tuning ranges derived from the existing model catalog."""
    profile = profile_for(node)
    if not profile:
        return None
    rated = profile['rated_torque_nm']
    fade_stop = min(90., profile['no_load_speed_rpm'] * .75)
    return dict(series=profile['series'], assist_cap_nm=round(rated * .2, 2),
                breakaway_cap_nm=round(rated * .5, 2),
                feedback_limit_nm=.30 if profile['series'] == '3532' else rated,
                speed_limit_rpm=min(120., profile['no_load_speed_rpm']),
                fade_start_rpm=fade_stop * 2 / 3, fade_stop_rpm=fade_stop,
                calibration_available=profile['series'] == '3532' and node.get('firmware') == '0.6.6',
                defaults=dict(coulomb_nm=.05, breakaway_nm=.20), direction_source='encoder')


def clamp(value, limit):
    return max(-limit, min(limit, value))


def identify(stages):
    """Fit direction-specific Coulomb friction and one viscous coefficient."""
    if len(stages) != 4:
        raise ValueError('需要正反向、两档速度的完整辨识数据')
    points = []
    for stage, target in zip(stages, SPEEDS):
        rows = stage['steady']
        if len(rows) < 20 or rows[-1]['t'] - rows[0]['t'] < .65:
            raise ValueError('稳定样本不足，不能生成补偿模型')
        # Average over a stable window: 0.01 Nm quantization can alternate
        # adjacent torque codes even when mean velocity is steady.
        v = statistics.mean(r['velocity_rpm'] for r in rows)
        torque = statistics.mean(r['torque_nm'] for r in rows)
        mad = statistics.median(abs(r['torque_nm'] - torque) for r in rows)
        if v * target <= 0 or abs(v - target) > .3 or torque * target <= 0:
            raise ValueError('转速或力矩方向不符，辨识无效')
        if mad > .035 or not .005 <= abs(torque) < CAL_TORQUE:
            raise ValueError('力矩波动或饱和，辨识无效')
        points.append(dict(target_rpm=target, velocity_rpm=v, torque_nm=torque,
                           torque_mad_nm=mad, count=len(rows)))
    slopes = []
    for slow, fast in ((points[0], points[2]), (points[1], points[3])):
        dv = (abs(fast['velocity_rpm']) - abs(slow['velocity_rpm'])) * math.pi / 30
        if dv < .025: raise ValueError('两档实测转速没有充分分离')
        slopes.append((abs(fast['torque_nm']) - abs(slow['torque_nm'])) / dv)
    viscous = max(0, statistics.mean(slopes))
    # Only a narrow low-speed interval was identified: bound extrapolation.
    viscous = min(viscous, .2)
    coulomb = []
    for ids in ((0, 2), (1, 3)):
        coulomb.append(max(0, statistics.median(abs(points[i]['torque_nm']) -
                          viscous * abs(points[i]['velocity_rpm']) * math.pi / 30 for i in ids)))
    if max(coulomb) > .16: raise ValueError('摩擦估计过大，超出本 demo 范围')
    return dict(valid=True, gravity=False, fc_positive_nm=coulomb[0], fc_negative_nm=coulomb[1],
                viscous_nm_s_rad=viscous, points=points, gain=.65, output_cap_nm=ASSIST_CAP,
                identified_speed_rpm=[.75, 1.5], time=time.time(),
                interpretation='空载稳速时的驱动力矩估计；不是外部力矩测量')


def assist_torque(model, velocity_rpm, previous, dt):
    """Partial compensation, zero at rest; no position, gravity or integral term."""
    v = number(velocity_rpm, -1000, 1000, '反馈转速')
    dt = number(dt, 0, .1, '控制周期')
    if abs(v) <= .15 or v * previous < 0:
        return 0.0
    fc = model['fc_positive_nm'] if v > 0 else model['fc_negative_nm']
    # Do not extrapolate viscous friction beyond the measured velocity range.
    friction = fc + model['viscous_nm_s_rad'] * min(abs(v), 1.5) * math.pi / 30
    fade_in = min(1, (abs(v) - .15) / .6)
    fade_start, fade_stop = model.get('fade_start_rpm', 20), model.get('fade_stop_rpm', 30)
    fade_out = max(0, min(1, (fade_stop - abs(v)) / (fade_stop-fade_start)))
    target = math.copysign(min(model.get('output_cap_nm', ASSIST_CAP), model.get('gain', .65) * friction) * fade_in * fade_out, v)
    limited = previous + clamp(target - previous, model.get('slew_nm_s', .25) * dt)
    return limited


def steady_enough(rows, target):
    if len(rows) < 24 or rows[-1]['t'] - rows[0]['t'] < 1.0:
        return False
    velocities = [r['velocity_rpm'] for r in rows]
    quarter = max(1, len(rows)//4)
    return (abs(statistics.mean(velocities)-target) <= .2
            and abs(statistics.mean(velocities[:quarter])-statistics.mean(velocities[-quarter:])) <= .2
            and max(velocities)-min(velocities) <= 1.5
            and all(v*target >= 0 for v in velocities))


class DragController:
    LEASE = 1.2

    def __init__(self, service, directory=None, clock=time.monotonic):
        self.service, self.clock = service, clock
        self.directory = Path(directory) if directory else None
        self.active, self.models, self.reports, self.calibration_results, self.tuning = {}, {}, {}, {}, {}
        self.owner = None
        self.lease_until = 0
        self.last_result = None
        self.native = None
        self.native_status = None
        # Models are session-bound. Saved reports never auto-enable compensation.
        self.saved_tuning, self.settings_error = {}, None
        if self.directory and (self.directory / 'manual-tuning.json').exists():
            try:
                self.saved_tuning = json.loads((self.directory / 'manual-tuning.json').read_text(encoding='utf-8'))['motors']
                if not isinstance(self.saved_tuning, dict):
                    raise ValueError('motors 必须为对象')
            except (OSError, ValueError, KeyError) as error:
                self.saved_tuning = {}
                self.settings_error = '读取已保存减阻参数失败：' + str(error)

    def tuning_identity(self, key):
        node = self.service.nodes[key]
        return '%d:%d:%s:%s' % (*key, node.get('model', ''), node.get('firmware', ''))

    def settings(self, key):
        profile = manual_profile(self.service.nodes[key])
        if profile:
            preset = preset_for(key, self.service.nodes[key])
            saved = self.saved_tuning.get(self.tuning_identity(key))
            profile['saved'] = bool(saved or preset)
            profile['fixed_preset'] = preset
            profile['breakaway_duration_ms'] = 100
            if preset:
                profile['defaults'] = dict(coulomb_nm=preset['fc_positive_nm'], breakaway_nm=preset['breakaway_nm'])
            if saved:
                profile['defaults'] = dict(saved)
        return profile

    def remember_tuning(self, key, model):
        saved = dict(self.saved_tuning)
        saved[self.tuning_identity(key)] = dict(coulomb_nm=model['fc_positive_nm'], breakaway_nm=model['breakaway_nm'])
        if self.directory:
            self.directory.mkdir(parents=True, exist_ok=True)
            path = self.directory / 'manual-tuning.json'
            temporary = path.with_suffix('.tmp')
            temporary.write_text(json.dumps(dict(version=1, motors=saved), ensure_ascii=False, indent=2), encoding='utf-8')
            temporary.replace(path)
        self.saved_tuning, self.settings_error = saved, None
        self.tuning[key] = model

    def heartbeat(self, owner):
        if self.active and self.clock() >= self.lease_until:
            self.halt(reason='减阻 demo 心跳超时')
        if self.active and owner == self.owner:
            self.lease_until = self.clock() + self.LEASE
            if self.native:self.native.send('HEARTBEAT')

    def start_follow(self, request):
        targets = request.get('targets')
        if not isinstance(targets, list) or not 1 <= len(targets) <= 8:
            raise ValueError('实机减阻需要 1–8 个映射关节')
        if self.active or self.service.motion.active:
            raise ValueError('请先停止已有控制任务，再开启实机减阻')
        keys = [(integer(t.get('port'), 0, 6, 'CAN 通道'), integer(t.get('id'), 1, 126, '电机 ID')) for t in targets]
        if len(set(keys)) != len(keys):
            raise ValueError('减阻目标不能重复')
        # Prepare every axis before tick() can send the first torque command.
        try:
            for port, ident in keys:
                self.start(dict(port=port, id=ident, kind='tune', ready=True, owner=request.get('owner')), follow=True)
            now = self.clock()
            for c in self.active.values():
                c['last_tick'] = now
            bridges=[self.service.bridge(port) for port,ident in keys]
            if all(hasattr(b,'interface') for b in bridges):
                if len({b.interface for b in bridges})!=1:
                    raise ValueError('当前 C++ 联动批次需要同一 CAN 接口')
                from native_drag import NativeDrag
                self.native=NativeDrag(bridges[0].interface,list(self.active.values()))
                self.native_status=self.native.snapshot()
            return dict(message='已按固定关节参数启动实机减阻；C++ 起步消抖 100 ms，起步补偿最长 100 ms。', targets=targets)
        except Exception:
            self.halt(reason='实机减阻启动未完成')
            raise

    def start(self, request, follow=False):
        if getattr(getattr(self.service, 'game', None), 'active', {}):
            raise ValueError('请先在游戏中停止碰撞反馈，再启动其他控制')
        port = integer(request.get('port'), 0, 6, 'CAN 通道')
        ident = integer(request.get('id'), 1, 126, '电机 ID')
        key = (port, ident)
        kind = request.get('kind')
        owner = request.get('owner')
        if kind not in ('calibrate', 'assist', 'baseline', 'tune'):
            raise ValueError('未知减阻 demo 模式')
        if request.get('ready') is not True or not isinstance(owner, str) or not 16 <= len(owner) <= 80:
            raise ValueError('请确认就绪并使用有效控制会话')
        if kind == 'calibrate' and request.get('unloaded') is not True:
            raise ValueError('空载辨识必须确认输出无负载、未穿戴且不施加手力')
        self.heartbeat(owner)
        node = self.service.nodes.get(key, {})
        limits = manual_profile(node)
        if not limits:
            raise ValueError('该型号尚未匹配减阻参数，当前支持 3532、4530、5036')
        if self.clock() - node.get('last_seen', 0) > 1.5:
            raise ValueError('电机反馈过期，请重新扫描')
        if kind in ('calibrate', 'assist') and not limits['calibration_available']:
            raise ValueError('该型号/固件请使用手动减阻；自动辨识暂限 3532 / 0.6.6')
        duration = None if follow else 60 if kind == 'calibrate' else number(request.get('duration', 120), 1, 600, 'demo 时长')
        model = self.models.get(key)
        if kind == 'tune':
            defaults = self.settings(key)['defaults']
            fc = number(request.get('coulomb_nm', defaults['coulomb_nm']), 0, limits['assist_cap_nm'], '手动摩擦补偿')
            boost = number(request.get('breakaway_nm', defaults['breakaway_nm']), fc, limits['breakaway_cap_nm'], '起步补偿')
            model = dict(source='manual_tuning', valid=False, gravity=False, gain=1.,
                         model_name=node['model'], firmware=node.get('firmware', ''), direction_source='encoder',
                         fc_positive_nm=fc, fc_negative_nm=fc, viscous_nm_s_rad=0.,
                         output_cap_nm=limits['assist_cap_nm'], slew_nm_s=max(1., fc / .05),
                         fade_start_rpm=limits['fade_start_rpm'], fade_stop_rpm=limits['fade_stop_rpm'],
                         breakaway_nm=boost, breakaway_slew_nm_s=max(2., boost / .1),
                         breakaway_duration_ms=100,
                         interpretation='现场手感调参，不是辨识测量结果')
            if follow:
                model = preset_for(key, node)
                if not model:
                    raise ValueError('该 ID、型号没有固定实机减阻参数')
                model['firmware'] = node.get('firmware', '')
            current = self.active.get(key)
            if current and current['kind'] == 'tune' and self.owner == owner:
                if current['follow']:
                    raise ValueError('请先停止实机联动减阻，再手动调参')
                self.remember_tuning(key, model)
                current.update(model=model, deadline=self.clock()+duration)
                self.service.motion.event('CAN%d/ID%d 手动补偿调整为 %.2f N·m' % (*key, fc))
                return dict(message='已更新手动减阻 %.2f N·m' % fc)
        if self.service.motion.active or key in self.active or len(self.active) >= (8 if follow else 2):
            raise ValueError('先停止当前电机任务；手动 demo 最多两台，实机联动最多八台')
        if self.active and (kind == 'calibrate' or self.owner != owner or
                            any(c['kind'] == 'calibrate' for c in self.active.values())):
            raise ValueError('辨识需逐台执行，且不可与其他控制会话并行')
        if kind == 'assist' and (not model or not model.get('valid')):
            raise ValueError('请先完成该电机本次连接的有效空载辨识')
        feedback = self.read(key, .003 if follow else .006)
        if abs(feedback['velocity_rpm']) > .15:
            raise ValueError('启动前电机必须静止')
        if kind == 'tune' and not follow: self.remember_tuning(key, model)
        now = self.clock()
        self.owner, self.lease_until = owner, now + self.LEASE
        self.active[key] = dict(kind=kind, follow=follow, port=port, id=ident, started=now, deadline=None if follow else now+duration,
                               last_tick=now, stage=-1, stage_started=now, phase='静止基线',
                               previous_position=feedback['position_deg'], displacement=0.0,
                               command=0.0, assist_ramp=0.0, steady=[], stages=[], samples=deque(maxlen=300) if follow else [],
                               rest_since=now, intent_anchor=0., boost_armed=True,
                               boost_until=0., boost_direction=0., boost_origin=0.,
                               motion_state='idle', motion_direction=0., intent_direction=0., intent_samples=0,
                               intent_last_position=0., last_motion_at=now, settle_since=None,
                               settle_min=0., settle_max=0., peak_speed=0.,
                               model=copy.deepcopy(model), feedback=feedback, period_ms=0, limits=limits,
                               phase_target_rpm=0.0, model_name=node['model'], firmware=node.get('firmware', ''))
        if kind == 'calibrate': self.models.pop(key, None)
        self.service.motion.event('已启动 CAN%d/ID%d %s' % (port, ident, kind))
        return dict(message='已启动%s；到时或撤销就绪自动停止。' %
                    {'calibrate':'空载辨识，保持输出端无外力', 'assist':'无重力减阻', 'baseline':'零力矩对照', 'tune':'手动减阻调试，可主动转动关节'}[kind])

    def read(self, key, wait=.006):
        bridge = self.service.bridge(key[0])
        replies = [m for m in bridge.query(key[1], b'\x00\x0e', wait) if m.get('state')]
        if len(replies) != 1: raise RuntimeError('缺少唯一新鲜反馈')
        self.service.update(key[0], replies)
        value = replies[0]
        for field in ('velocity_rpm', 'torque_nm', 'position_deg'):
            number(value.get(field), -10000, 10000, field)
        if value['fault'] or any(bridge.bus[k] for k in ('fault', 'tx_errors', 'rx_errors')):
            raise RuntimeError('电机或 CAN 存在故障')
        return value

    def write(self, key, torque, wait=.006):
        if isinstance(torque, dict):
            payload, _ = motion_command('velocity', torque['velocity_rpm'], 1.5, 2)
            effective = None  # Native velocity mode does not accept a torque command/cap.
        else:
            payload, effective = motion_command('torque', torque)
        bridge = self.service.bridge(key[0])
        values = [v for v in bridge.query(key[1], payload, wait) if v.get('state')]
        self.service.update(key[0], values)
        if len(values) != 1 or values[0]['fault'] or any(bridge.bus[k] for k in ('fault', 'tx_errors', 'rx_errors')):
            raise RuntimeError('力矩下发反馈缺失或总线异常')
        return effective

    def calibration_command(self, c, value, now, dt):
        elapsed = now - c['stage_started']
        if c['phase'] in ('静止基线', '阶段停顿'):
            c['phase_target_rpm'] = 0
            if elapsed >= .7 and abs(value['velocity_rpm']) <= .15:
                c['stage'] += 1
                if c['stage'] == len(SPEEDS):
                    return None
                c.update(phase='稳速辨识', stage_started=now, steady=[], stage_origin=c['displacement'])
            elif elapsed > 2:
                raise RuntimeError('停顿阶段未能静止')
            return 0.0
        target = SPEEDS[c['stage']]
        c['phase_target_rpm'] = target
        if (c['displacement']-c['stage_origin'])*math.copysign(1, target) < -.5:
            raise RuntimeError('辨识运动方向与速度指令不符')
        command = dict(velocity_rpm=target)
        if elapsed > .35:
            c['steady'].append(dict(t=now-c['started'], velocity_rpm=value['velocity_rpm'], torque_nm=value['torque_nm']))
            c['steady'] = [r for r in c['steady'] if now-c['started']-r['t'] <= 1.2]
        if steady_enough(c['steady'], target):
            c['stages'].append(dict(target_rpm=target, steady=c['steady']))
            c.update(phase='阶段停顿', stage_started=now)
            return 0.0
        if elapsed > 9:
            raise RuntimeError('当前速度未形成稳定样本，停止辨识')
        return command

    def human_assist(self, c, value, now, dt):
        """Latch one encoder-directed stroke; never power its opposite rebound.

        Encoder-only feedback cannot distinguish a person's reversal from elastic
        recoil. After a stop/reversal, zero torque must persist through a quiet
        interval before a new stroke may be assisted.
        """
        v, displacement = value['velocity_rpm'], c['displacement']
        previous = c['intent_last_position']
        delta = displacement-previous
        c['intent_last_position'] = displacement
        changed = abs(delta) >= .036-1e-8
        if changed: c['last_motion_at'] = now

        def settle():
            c.update(motion_state='settling', motion_direction=0., boost_until=0.,
                     assist_ramp=0., settle_since=None, intent_samples=0, intent_direction=0.)
            return 0.

        if c['motion_state'] == 'settling':
            if abs(v) > .15:
                c['settle_since'] = None
            elif c['settle_since'] is None:
                c.update(settle_since=now, settle_min=displacement, settle_max=displacement)
            else:
                c['settle_min'] = min(c['settle_min'], displacement)
                c['settle_max'] = max(c['settle_max'], displacement)
                if c['settle_max']-c['settle_min'] > .072+1e-8:
                    c.update(settle_since=now, settle_min=displacement, settle_max=displacement)
                elif now-c['settle_since'] >= .25:
                    c.update(motion_state='idle', intent_anchor=displacement, intent_samples=0,
                             intent_direction=0., boost_armed=True, peak_speed=0.)
            return 0.

        if c['motion_state'] == 'idle':
            if changed:
                direction = math.copysign(1, delta)
                if direction != c['intent_direction']:
                    c.update(intent_direction=direction, intent_anchor=previous, intent_samples=1)
                else:
                    c['intent_samples'] += 1
            elif now-c['last_motion_at'] > .35:
                c.update(intent_anchor=displacement, intent_direction=0., intent_samples=0)
            direction = c['intent_direction']
            # Three encoder counts, at least two distinct advancing samples,
            # and matching measured velocity. A one-count jitter cannot start.
            if (c['intent_samples'] < 2 or (displacement-c['intent_anchor'])*direction < .108-1e-8
                    or v*direction < .06-1e-8):
                return 0.
            c.update(motion_state='moving', motion_direction=direction, boost_armed=False,
                     boost_until=now+c['model'].get('breakaway_duration_ms', 100)/1000,
                     boost_direction=direction, boost_origin=displacement, peak_speed=abs(v))

        direction = c['motion_direction']
        if v*direction < -.15 or (changed and delta*direction < 0):
            return settle()
        c['peak_speed'] = max(c['peak_speed'], abs(v))
        if now-c['last_motion_at'] >= .12:
            return settle()
        if now < c['boost_until']:
            if abs(v) >= 3 or abs(displacement-c['boost_origin']) >= .75:
                c['boost_until'] = 0.
            else:
                target = direction*c['model']['breakaway_nm']
                return c['assist_ramp']+clamp(target-c['assist_ramp'], c['model'].get('breakaway_slew_nm_s', 2)*dt)
        if abs(v) <= max(.15, min(.75, c['peak_speed']*.1)):
            return settle()
        # Fade early when decelerating from a faster stroke; no holding torque.
        deceleration_gain = min(1., abs(v)/min(4., c['peak_speed']*.3)) if c['peak_speed'] >= 3 else 1.
        return assist_torque(c['model'], v, c['assist_ramp'], dt)*deceleration_gain

    def tick(self):
        if not self.active: return
        now = self.clock()
        if now >= self.lease_until:
            self.halt(reason='减阻 demo 心跳超时')
            return
        if self.native:
            self.native_tick()
            return
        for key, c in list(self.active.items()):
            try:
                now = self.clock()
                dt = now - c['last_tick']
                if dt > .1: raise RuntimeError('减阻控制周期超过 100 ms')
                if dt < .01: continue
                if c['deadline'] is not None and now >= c['deadline']:
                    self.halt(*key, reason='demo 设定时长结束', completed=c['kind'] != 'calibrate')
                    continue
                c['last_tick'], c['period_ms'] = now, round(dt * 1000, 2)
                value = self.read(key, .003 if c['follow'] else .006)
                c['feedback'] = value
                # Feedback query time counts towards the pre-send deadline.
                if self.clock() - now > .05: raise RuntimeError('反馈查询延迟过大')
                torque_limit = c['limits']['feedback_limit_nm']
                if abs(value['torque_nm']) > torque_limit:
                    raise RuntimeError('反馈力矩超过 %.2f N·m' % torque_limit)
                if c['kind'] == 'calibrate' and abs(value['torque_nm']) > CAL_TORQUE:
                    raise RuntimeError('辨识反馈力矩超过 0.18 N·m')
                speed_limit = CAL_SPEED if c['kind'] == 'calibrate' else c['limits']['speed_limit_rpm'] if c['kind'] == 'tune' else min(45, c['limits']['speed_limit_rpm'])
                if abs(value['velocity_rpm']) > speed_limit: raise RuntimeError('demo 速度超限')
                delta = (value['position_deg'] - c['previous_position'] + 1179.648) % 2359.296 - 1179.648
                c['displacement'] += delta
                c['previous_position'] = value['position_deg']
                if c['kind'] == 'calibrate' and abs(c['displacement']) > CAL_EXCURSION:
                    raise RuntimeError('辨识偏离起点超过 20°，本次数据不采纳')
                if c['kind'] == 'calibrate':
                    target = self.calibration_command(c, value, now, dt)
                    if target is None:
                        model = identify(c['stages'])
                        model.update(port=key[0], id=key[1], model=c['model_name'], firmware=c['firmware'])
                        self.models[key] = model
                        self.halt(*key, reason='空载辨识完成，模型已生成', completed=True)
                        continue
                elif c['kind'] == 'baseline':
                    target = 0.0
                    c['phase'] = '零力矩对照，可手动拖动'
                else:
                    c['assist_ramp'] = self.human_assist(c, value, now, dt) if c['kind'] == 'tune' else assist_torque(c['model'], value['velocity_rpm'], c['assist_ramp'], dt)
                    # Keep slew state unquantized so a sub-LSB step accumulates.
                    target = math.copysign(math.floor(abs(c['assist_ramp']) * 100 + 1e-8) / 100, c['assist_ramp'])
                    c['phase'] = ({'idle':'静止零力矩，等待连续手动位移', 'moving':'沿已确认方向减阻',
                                   'settling':'停止或回弹，零力矩等待稳定'}[c['motion_state']]
                                  if c['kind'] == 'tune' else '无重力摩擦补偿，可手动拖动')
                # Only calibration has a velocity target. Assist uses measured
                # velocity with deadband and never learns from the user's force.
                c['command'] = self.write(key, target, .003 if c['follow'] else .006)
                c['samples'].append(dict(t=round(now-c['started'], 5), command_nm=c['command'],
                                         command_kind='velocity' if isinstance(target, dict) else 'torque',
                                         phase=c['phase'], target_rpm=c['phase_target_rpm'],
                                         breakaway_active=c['kind'] == 'tune' and now < c['boost_until'],
                                         motion_state=c['motion_state'], motion_direction=c['motion_direction'],
                                         displacement_deg=c['displacement'], **value))
            except Exception as error:
                self.halt(*key, reason=str(error))

    def native_tick(self):
        try:
            data=self.native.snapshot();self.native_status=data
            now=self.clock()
            reasons={1:'C++ 控制心跳超时',2:'C++ 电机反馈超时',3:'C++ CAN 错误',4:'电机故障',
                     5:'C++ 控制周期超过 20 ms',6:'C++ CAN 发送失败',7:'速度或反馈力矩超限'}
            for a in data['axes']:
                key=next((k for k in self.active if k[1]==a['id']),None)
                if key is None:continue
                c=self.active[key]
                if not a['active']:
                    self.halt(*key,reason=reasons.get(a['error'],'C++ 控制已停止'));continue
                if a['age_ms']>100:continue
                value=dict(id=a['id'],state=True,fault=a['fault'],position_deg=a['position_deg'],
                           velocity_rpm=a['velocity_rpm'],torque_nm=a['torque_nm'])
                self.service.update(key[0],[value])
                self.service.nodes[key]['last_seen']=time.monotonic()-(a['age_ms']+data['snapshot_age_ms'])/1000
                c['displacement']+=(value['position_deg']-c['previous_position']+1179.648)%2359.296-1179.648
                c['previous_position']=value['position_deg'];c['feedback']=value;c['command']=a['command']
                c['period_ms']=round(1000/max(1,a['tx_hz']),3)
                c['motion_state']=['idle','moving','decelerating','confirming'][a['phase']]
                c['motion_direction']=1 if a['command']>0 else -1 if a['command']<0 else 0
                c['phase']=['C++ 静止零力矩','C++ 连续减阻','C++ 减速撤力','C++ 起步消抖中（连续同向 100 ms）'][a['phase']]
                c['samples'].append(dict(t=round(now-c['started'],5),command_nm=c['command'],
                    command_kind='torque',phase=c['phase'],target_rpm=0,breakaway_active=a['boost'],
                    motion_state=c['motion_state'],motion_direction=c['motion_direction'],
                    displacement_deg=c['displacement'],**value))
        except Exception as error:self.halt(reason=str(error))

    def halt(self, port=None, ident=None, reason='用户停止减阻 demo', completed=False):
        keys = [k for k in self.active if (port is None or k[0] == port) and (ident is None or k[1] == ident)]
        native_error=None
        if self.native and keys:
            try:
                if len(keys)==len(self.active):self.native.stop()
                else:
                    for key in keys:self.native.stop(key[1])
            except Exception as error:
                native_error=str(error)
                self.native.close();self.native=None
                keys=list(self.active)  # Lost native owner: cancel every owned axis.
        for key in keys:
            c = self.active.pop(key)  # Cancel before any STOP I/O.
            errors, stop_feedback = [native_error] if native_error else [], None
            for _ in range(2):
                try:
                    values = self.service.bridge(key[0]).query(key[1], b'\x01\x0e', .006)
                    self.service.update(key[0], values)
                    states = [v for v in values if v.get('state')]
                    if len(states) != 1 or states[0]['fault']:
                        raise RuntimeError('停止后的状态反馈缺失、不唯一或有故障')
                    stop_feedback = states[0]
                except Exception as error: errors.append(str(error))
            completed = completed and not errors
            if errors and c['kind'] == 'calibrate': self.models.pop(key, None)
            report = dict(port=key[0], id=key[1], kind=c['kind'], completed=completed,
                          model_name=c['model_name'], firmware=c['firmware'], limits=c['limits'], direction_source='encoder',
                          reason=reason, stop_errors=errors, time=time.time(),
                          terminal_feedback=c['feedback'], stop_feedback=stop_feedback,
                          tuning_model=c['model'] if c['kind'] == 'tune' else None,
                          follow=c['follow'], model=self.models.get(key), stages=c['stages'], samples=list(c['samples']))
            self.reports[key] = report
            result = {k:v for k,v in report.items() if k not in ('samples', 'stages')}
            result['samples_count'] = len(c['samples'])
            self.last_result = result
            if c['kind'] == 'calibrate': self.calibration_results[key] = result
            if self.directory:
                try:
                    self.directory.mkdir(parents=True, exist_ok=True)
                    name = '%d-can%d-id%d-%s.json' % (time.time_ns(), *key, c['kind'])
                    path = self.directory / name
                    path.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
                    result['file'] = name
                except Exception as error: result['save_error'] = str(error)
            self.service.motion.event('CAN%d/ID%d：%s%s' % (*key, reason, '；停止发送失败' if errors else ''),
                                      'info' if completed else 'warning', result)
        if not self.active:
            self.owner = None
            if self.native:self.native.close();self.native=None

    def snapshot(self):
        fields = ('kind', 'follow', 'port', 'id', 'phase', 'stage', 'phase_target_rpm', 'command',
                  'displacement', 'feedback', 'period_ms', 'motion_state', 'motion_direction')
        return dict(owner=self.owner, realtime=copy.deepcopy(self.native_status), active=[dict({k:c[k] for k in fields}, remaining_s=None if c['follow'] else round(max(0, c['deadline']-self.clock()), 1),
                                  parameters=copy.deepcopy(c['model']),
                                  samples_count=len(c['samples'])) for c in self.active.values()],
                    models={('%d:%d' % k):copy.deepcopy(v) for k,v in self.models.items()},
                    tuning={('%d:%d' % k):copy.deepcopy(v) for k,v in self.tuning.items()
                            if k in self.service.nodes and v['model_name'] == self.service.nodes[k].get('model')
                            and v['firmware'] == self.service.nodes[k].get('firmware', '')},
                    motors={('%d:%d' % k):self.settings(k) for k in self.service.nodes},
                    calibration_results={('%d:%d' % k):copy.deepcopy(v) for k,v in self.calibration_results.items()},
                    last_result=copy.deepcopy(self.last_result), gravity=False, direction_source='encoder', settings_error=self.settings_error)
