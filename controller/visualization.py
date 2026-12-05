"""Motor-to-URDF references and posture calibration bookkeeping; no transport access."""
import copy
import json
import math
import hashlib
import time
from pathlib import Path

JOINTS = [side + '_' + joint for side in ('left', 'right')
          for joint in ('shoulder_1', 'shoulder_2', 'elbow', 'wrist')]
ARMS_DOWN = {'shoulder_1': 0., 'shoulder_2': 0., 'elbow': -69.2773646984571, 'wrist': 0.}


def defaults():
    ids = dict(zip(JOINTS, (1, 2, 3, 4, 6, 7, 8, 9)))
    return dict(version=1, joints={name:dict(port=0, motor_id=ids.get(name), direction=1,
                ratio=1., zero_motor_deg=None, offset_deg=0., reference_model=None,
                reference_firmware=None, reference_pose=None, reference_status=None) for name in JOINTS})


def numeric(value, low, high, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError(label + '超出有效范围')
    return value


def validate(config):
    if not isinstance(config, dict) or config.get('version') != 1 or set(config.get('joints', {})) != set(JOINTS):
        raise ValueError('三维映射格式无效')
    result, used = defaults(), set()
    for name in JOINTS:
        row = config['joints'][name]
        port, ident = row.get('port'), row.get('motor_id')
        if type(port) is not int or not 0 <= port <= 6:
            raise ValueError('CAN 通道必须为 0–6')
        if ident is not None and (type(ident) is not int or not 1 <= ident <= 126):
            raise ValueError('电机 ID 必须为 1–126 或未映射')
        if ident is not None:
            if (port, ident) in used: raise ValueError('同一电机不能重复映射到两个 URDF 关节')
            used.add((port, ident))
        sign = row.get('direction')
        if type(sign) is not int or sign not in (-1, 1): raise ValueError('方向必须为 +1 或 -1')
        ratio = numeric(row.get('ratio'), .001, 1000, '外部传动倍率')
        offset = numeric(row.get('offset_deg'), -3600, 3600, '显示偏移')
        zero = row.get('zero_motor_deg')
        if zero is not None: numeric(zero, -1179.648, 1179.612, '原始参考角度')
        result['joints'][name].update(port=port, motor_id=ident, direction=sign, ratio=ratio,
                                      zero_motor_deg=zero, offset_deg=offset)
        for field in ('reference_model', 'reference_firmware'):
            value = row.get(field)
            if value is not None and (not isinstance(value, str) or len(value) > 80):
                raise ValueError('参考电机信息无效')
            result['joints'][name][field] = value
        for field, choices in [('reference_pose', (None, 'urdf_rest', 'arms_down')),
                               ('reference_status', (None, 'verified', 'uncertain'))]:
            if row.get(field) not in choices: raise ValueError('参考姿态状态无效')
            result['joints'][name][field] = row.get(field)
    return result


class Visualization:
    def __init__(self, path):
        self.path = Path(path)
        self.report_path = self.path.with_name('visualization-calibration.json')
        self.last_calibration = None
        self.error = None
        self.config = defaults()
        if self.path.exists():
            try: self.config = validate(json.loads(self.path.read_text(encoding='utf-8')))
            except (ValueError, TypeError, KeyError, OSError) as error:
                self.error = str(error)
        if self.report_path.exists():
            try: self.last_calibration = json.loads(self.report_path.read_text(encoding='utf-8'))
            except (ValueError, OSError): pass

    @property
    def revision(self):
        return hashlib.sha256(json.dumps(self.config, sort_keys=True).encode()).hexdigest()[:16]

    def snapshot(self):
        return dict(config=copy.deepcopy(self.config), config_error=self.error, revision=self.revision,
                    last_calibration=copy.deepcopy(self.last_calibration),
                    poses={'arms_down':dict(label='伸直并拢 · 竖直向下', offsets_deg=ARMS_DOWN)},
                    feedback_max_age_ms=500, actuation_enabled=False, live_friction_enabled=True,
                    note='离线姿态不发送运动目标；实机跟随自动启用固定减阻力矩。普通参考仅修改显示；垂臂校准会写入并保存电机零位。')

    def persist(self, config):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temp = self.path.with_suffix('.tmp')
        temp.write_text(json.dumps(config, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf-8')
        temp.replace(self.path)
        self.config, self.error = config, None
        return self.snapshot()

    def save(self, config):
        config = validate(config)
        for name, row in config['joints'].items():
            old = self.config['joints'][name]
            if (old['port'], old['motor_id']) != (row['port'], row['motor_id']):
                row.update(zero_motor_deg=None, reference_model=None, reference_firmware=None,
                           reference_pose=None, reference_status=None)
        return dict(self.persist(config), message='已保存逐关节显示映射；未发送电机控制指令。')

    def capture(self, state, names):
        if not isinstance(names, list) or not names or len(set(names)) != len(names) or any(n not in JOINTS for n in names):
            raise ValueError('请选择有效的 URDF 关节')
        if not state.get('connected') or state.get('demo'):
            raise ValueError('需要连接真实电机后记录参考')
        config = copy.deepcopy(self.config)
        captured, skipped = [], []
        for name in names:
            row = config['joints'][name]
            matches = [n for n in state.get('nodes', []) if (n.get('port'), n.get('id')) == (row['port'], row['motor_id'])]
            bus = state.get('buses', {}).get(str(row['port']), {})
            n = matches[0] if len(matches) == 1 else {}
            age, position, speed = n.get('age_ms'), n.get('position_deg'), n.get('velocity_rpm')
            fresh = n.get('online') and isinstance(age, (int, float)) and 0 <= age <= 500
            values_ok = all(type(v) in (int, float) and math.isfinite(v) for v in (position, speed))
            bus_ok = all(type(bus.get(k)) is int and bus[k] == 0 for k in ('fault', 'tx_errors', 'rx_errors'))
            if not fresh or not values_ok or n.get('fault') != 0 or not bus_ok or abs(speed) > .15:
                skipped.append(name)
                continue
            row.update(zero_motor_deg=position, offset_deg=0., reference_model=n.get('model'),
                       reference_firmware=n.get('firmware'), reference_pose='urdf_rest', reference_status='verified')
            captured.append(name)
        if not captured: raise ValueError('没有可记录的静止在线轴；请检查连接和映射')
        return dict(self.persist(validate(config)), captured=captured, skipped=skipped,
                    message='已对齐 %d 个在线静止轴；仅修改显示参考，不写入电机零位。' % len(captured))

    def calibration_plan(self, state, req):
        if req.get('confirmed') is not True or req.get('pose') != 'arms_down':
            raise ValueError('请确认已摆好伸直向下姿势')
        scope = req.get('scope')
        if scope not in ('left', 'right', 'both'): raise ValueError('请选择左臂、右臂或双臂')
        if not state.get('connected') or state.get('demo') or not state.get('allow_control'):
            raise ValueError('需要连接真实电机并启用配置写入')
        if state.get('motion', {}).get('active') or state.get('free_drag', {}).get('active'):
            raise ValueError('请先停止综合控制和减阻任务')
        names = [n for n in JOINTS if scope == 'both' or n.startswith(scope+'_')]
        targets = []
        for name in names:
            row = self.config['joints'][name]
            matches = [n for n in state.get('nodes', []) if (n.get('port'), n.get('id')) == (row['port'], row['motor_id'])]
            n = matches[0] if len(matches) == 1 else {}
            bus = state.get('buses', {}).get(str(row['port']), {})
            values = [n.get('age_ms'), n.get('velocity_rpm'), n.get('position_deg')]
            if (not n.get('online') or not all(type(v) in (int,float) and math.isfinite(v) for v in values)
                    or not 0 <= values[0] <= 500 or abs(values[1]) > .15 or n.get('fault') != 0
                    or any(bus.get(k) != 0 for k in ('fault', 'tx_errors', 'rx_errors'))):
                raise ValueError('所选手臂全部关节须在线、静止且无错误：%s / ID %s' % (name, row['motor_id']))
            targets.append(dict(name=name, port=row['port'], id=row['motor_id'],
                                model=n.get('model'), firmware=n.get('firmware')))
        return targets

    def report(self, value):
        self.report_path.parent.mkdir(parents=True, exist_ok=True)
        temp = self.report_path.with_suffix('.tmp')
        temp.write_text(json.dumps(value, ensure_ascii=False, indent=2), encoding='utf-8')
        temp.replace(self.report_path)
        self.last_calibration = value

    def begin_calibration(self, targets, scope):
        before = copy.deepcopy(self.config)
        pending = copy.deepcopy(before)
        for target in targets:
            pending['joints'][target['name']].update(zero_motor_deg=None, reference_status='uncertain')
        self.persist(pending)
        self.report(dict(time=time.time(), scope=scope, pose='arms_down', complete=False,
                         message='校准正在执行；若连接中断，请核对电机零位结果。', targets=targets))
        return before

    def finish_calibration(self, targets, before, result):
        config = copy.deepcopy(self.config)
        outcomes = {(r['port'], r['id']):r for r in result['results']}
        for target in targets:
            name = target['name']; outcome = outcomes[(target['port'], target['id'])]
            if outcome['status'] == 'not_started':
                config['joints'][name] = before['joints'][name]
            elif outcome['zero_verified']:
                config['joints'][name].update(zero_motor_deg=outcome['after_deg'],
                    offset_deg=ARMS_DOWN[name.split('_',1)[1]], reference_model=target['model'],
                    reference_firmware=target['firmware'], reference_pose='arms_down', reference_status='verified')
        self.persist(validate(config))
        completed = sum(r['save_verified'] for r in result['results'])
        message = ('垂臂零位校准完成，%d 台电机设零并保存；断电保持待重新上电复核。' % completed
                   if result['complete'] else '校准未全部完成，%d 台已设零并保存；请查看逐 ID 结果，勿直接重复写入。' % completed)
        if result.get('preflight_error'):
            message = '校准前检查未通过，未发送设零指令：'+result['preflight_error']
        self.report(dict(self.last_calibration, **result, message=message))
        return dict(self.snapshot(), complete=result['complete'], message=message)

    def calibration_failed(self, error):
        self.report(dict(self.last_calibration, complete=False, message='校准中断：'+str(error)))
