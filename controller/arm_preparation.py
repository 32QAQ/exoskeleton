"""Joint naming, calibration candidates and offline feedback maths; no CAN writes."""
import copy
import json
import math
import time
import uuid
from pathlib import Path

from motor_profiles import profile_for


def finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def numeric(value, low, high, label):
    if not finite(value) or not low <= value <= high:
        raise ValueError('%s 必须为 %s～%s 的有限数值' % (label, low, high))
    return value


def calibration_issues(joint):
    c = joint['calibration']
    issues = []
    if not joint.get('axis'):
        issues.append('动作轴向待确认')
    if c.get('verified') is not True:
        issues.append('标定未确认')
    if c.get('transmission') != 'independent':
        issues.append('传动及耦合关系待确认')
    if type(c.get('direction')) is not int or c['direction'] not in (-1, 1):
        issues.append('正方向待标定')
    if not finite(c.get('motor_deg_per_joint_deg')) or c['motor_deg_per_joint_deg'] <= 0:
        issues.append('外部传动比待标定')
    if not finite(c.get('zero_motor_deg')):
        issues.append('软件零位待标定')
    if not (finite(c.get('min_deg')) and finite(c.get('max_deg')) and c['min_deg'] < c['max_deg']):
        issues.append('关节行程待标定')
    for field, label in [('max_velocity_deg_s', '关节速度限值'), ('max_torque_nm', '关节力矩限值'),
                         ('max_motor_torque_nm', '电机力矩限值')]:
        if not finite(c.get(field)) or c[field] <= 0:
            issues.append(label + '待标定')
    return issues


def validate_config(config):
    if not isinstance(config, dict) or type(config.get('schema_version')) is not int or config['schema_version'] != 1:
        raise ValueError('关节配置版本无效')
    if config.get('side') not in ('left', 'right', 'unassigned'):
        raise ValueError('左右侧配置无效')
    if config.get('feedback_mode') != 'preview_only':
        raise ValueError('准备层只支持 preview_only，不能启用电机输出')
    if not isinstance(config.get('rig_id'), str) or not config['rig_id'].strip():
        raise ValueError('缺少设备标识')
    numeric(config.get('max_state_age_ms'), 20, 200, '状态有效期 ms')
    joints = config.get('joints')
    if not isinstance(joints, list) or not 1 <= len(joints) <= 10:
        raise ValueError('关节列表长度无效')
    keys, addresses = set(), set()
    for joint in joints:
        if not isinstance(joint, dict):
            raise ValueError('关节配置必须是对象')
        for name in ('key', 'label', 'expected_series'):
            if not isinstance(joint.get(name), str) or not joint[name].strip():
                raise ValueError('关节缺少 ' + name)
        if joint.get('region') not in ('shoulder', 'elbow', 'wrist'):
            raise ValueError('关节区域无效')
        if joint.get('axis') is not None and (not isinstance(joint['axis'], str) or not joint['axis'].strip()):
            raise ValueError('动作轴向无效')
        for name, high in [('port', 6), ('motor_id', 126)]:
            if type(joint.get(name)) is not int or not (0 if name == 'port' else 1) <= joint[name] <= high:
                raise ValueError('电机地址无效')
        address = (joint['port'], joint['motor_id'])
        if joint['key'] in keys or address in addresses:
            raise ValueError('关节名称或电机地址重复')
        keys.add(joint['key']); addresses.add(address)
        c = joint.get('calibration')
        if not isinstance(c, dict) or type(c.get('verified')) is not bool:
            raise ValueError('标定结构无效')
        if c.get('verified') and calibration_issues(joint):
            raise ValueError('标为已确认的关节仍缺少标定数据')
    return copy.deepcopy(config)


class ArmPreparation:
    def __init__(self, config_path, records_dir):
        self.records_dir = Path(records_dir)
        self.seq = 0
        self.config_error = None
        try:
            self.config = validate_config(json.loads(Path(config_path).read_text(encoding='utf-8-sig')))
        except (OSError, ValueError, TypeError) as error:
            self.config = None
            self.config_error = str(error)

    def snapshot(self, state):
        self.seq += 1
        result = dict(v=1, type='joint_state', snapshot_seq=self.seq, host_time_ns=time.time_ns(),
                      source='simulation' if state.get('demo') else 'rdk_socketcan',
                      connected=bool(state.get('connected')), feedback_mode='preview_only',
                      actuation_enabled=False, body_pose_available=False, game_feedback_ready=False,
                      config_error=self.config_error, joints=[], raw_ready=False, preview_ready=False,
                      active_motor_tasks=len(state.get('motion', {}).get('active', [])))
        if self.config is None:
            return result
        result.update(rig_id=self.config['rig_id'], side=self.config['side'],
                      max_state_age_ms=self.config['max_state_age_ms'])
        for j in self.config['joints']:
            matches = [n for n in state.get('nodes', []) if (n.get('port'), n.get('id')) == (j['port'], j['motor_id'])]
            n = matches[0] if len(matches) == 1 else {}
            errors = []
            if not state.get('connected'):
                errors.append('主控未连接')
            if len(matches) != 1:
                errors.append('未发现唯一电机节点')
            age = n.get('age_ms')
            fresh = n.get('online') is True and finite(age) and 0 <= age <= self.config['max_state_age_ms']
            if not fresh:
                errors.append('反馈缺失或超时')
            if type(n.get('fault')) is not int or n['fault'] != 0:
                errors.append('电机故障或状态未知')
            bus = state.get('buses', {}).get(str(j['port']), {})
            if any(type(bus.get(k)) is not int or bus[k] != 0 for k in ('fault', 'tx_errors', 'rx_errors')):
                errors.append('总线异常或状态未知')
            profile = profile_for(n)
            if not profile or profile['series'] != j['expected_series']:
                errors.append('电机型号与关节配置不符')
            if any(not finite(n.get(k)) for k in ('position_deg', 'velocity_rpm', 'torque_nm')):
                errors.append('原始读数无效')
            calibration = calibration_issues(j)
            raw_valid = not errors
            c = j['calibration']
            angle = velocity = None
            if raw_valid and not calibration:
                ratio, sign = c['motor_deg_per_joint_deg'], c['direction']
                angle = sign * (n['position_deg'] - c['zero_motor_deg']) / ratio
                velocity = sign * n['velocity_rpm'] * 6 / ratio
                if not (math.isfinite(angle) and math.isfinite(velocity)):
                    errors.append('关节换算结果无效')
                    angle = velocity = None
                else:
                    if not c['min_deg'] <= angle <= c['max_deg']:
                        errors.append('关节位置超出标定范围')
                    if abs(velocity) > c['max_velocity_deg_s']:
                        errors.append('关节速度超出标定范围')
                    if abs(n['torque_nm']) > c['max_motor_torque_nm']:
                        errors.append('电机反馈力矩超出标定范围')
            raw = {field: n.get(field) if finite(n.get(field)) else None for field in
                   ('position_deg', 'velocity_rpm', 'torque_nm', 'age_ms', 'responses')}
            row = dict(key=j['key'], label=j['label'], region=j['region'], axis=j['axis'],
                       port=j['port'], motor_id=j['motor_id'], expected_series=j['expected_series'],
                       model=n.get('model'), raw=raw, raw_valid=raw_valid,
                       calibration_complete=not calibration, calibration_issues=calibration,
                       position_deg=angle, velocity_deg_s=velocity,
                       valid=not errors and not calibration, issues=errors + calibration)
            result['joints'].append(row)
        result['raw_ready'] = all(j['raw_valid'] for j in result['joints'])
        result['preview_ready'] = all(j['valid'] for j in result['joints']) and not result['active_motor_tasks']
        return result

    def capture_reference(self, state):
        snapshot = self.snapshot(state)
        if not snapshot['raw_ready'] or snapshot['active_motor_tasks']:
            raise ValueError('记录参考需要全部映射电机反馈有效，且没有运动任务')
        if any(abs(j['raw']['velocity_rpm']) > .15 for j in snapshot['joints']):
            raise ValueError('电机正在移动，请静止后记录参考')
        record = dict(v=1, type='joint_reference_candidate', verified=False,
                      note='原始参考候选；不表示机械零位，不修改电机或当前标定。', snapshot=snapshot)
        self.records_dir.mkdir(parents=True, exist_ok=True)
        name = 'reference-%d-%s.json' % (time.time_ns(), uuid.uuid4().hex[:8])
        with (self.records_dir / name).open('x', encoding='utf-8') as f:
            json.dump(record, f, ensure_ascii=False, indent=2, allow_nan=False)
        return dict(file=name, source=snapshot['source'], verified=False,
                    message='已保存原始参考候选；未修改零位或标定。')

    def preview(self, state, request):
        """PD torque calculation only. This method cannot access the motor transport."""
        if not isinstance(request, dict):
            raise ValueError('预览请求无效')
        rows = {r['key']: r for r in self.snapshot(state)['joints']}
        items = request.get('joints')
        if not isinstance(items, list) or not 1 <= len(items) <= 10:
            raise ValueError('预览需要 1–10 个明确的关节目标')
        if state.get('motion', {}).get('active'):
            raise ValueError('先停止当前电机任务，再进行关节反馈预览')
        result, seen = [], set()
        for item in items:
            if not isinstance(item, dict) or not isinstance(item.get('key'), str):
                raise ValueError('关节目标结构无效')
            key = item['key']
            if key in seen or key not in rows:
                raise ValueError('未知或重复的关节名称')
            seen.add(key)
            row = rows[key]
            if not row['valid']:
                raise ValueError(row['label'] + '：' + '；'.join(row['issues']))
            j = next(j for j in self.config['joints'] if j['key'] == key)
            c = j['calibration']
            target = numeric(item.get('target_deg'), c['min_deg'], c['max_deg'], '目标角度')
            kp = numeric(item.get('kp', 0), 0, 20, 'Kp N·m/rad')
            kd = numeric(item.get('kd', 0), 0, 2, 'Kd N·m·s/rad')
            speed = numeric(item.get('velocity_deg_s', 0), -c['max_velocity_deg_s'], c['max_velocity_deg_s'], '目标速度 °/s')
            ff = numeric(item.get('feedforward_nm', 0), -c['max_torque_nm'], c['max_torque_nm'], '前馈力矩 N·m')
            torque = kp * math.radians(target-row['position_deg']) + kd * math.radians(speed-row['velocity_deg_s']) + ff
            if not finite(torque):
                raise ValueError('计算力矩无效，请检查标定和目标范围')
            node = next(n for n in state['nodes'] if (n['port'], n['id']) == (j['port'], j['motor_id']))
            motor_limit = min(c['max_motor_torque_nm'], profile_for(node)['rated_torque_nm'])
            joint_limit = min(c['max_torque_nm'], motor_limit*c['motor_deg_per_joint_deg'])
            limited = min(joint_limit, max(-joint_limit, torque))
            motor_torque = c['direction'] * limited / c['motor_deg_per_joint_deg']
            if not finite(motor_torque):
                raise ValueError('电机力矩换算无效，请检查传动比')
            result.append(dict(key=key, requested_joint_torque_nm=torque, joint_torque_nm=limited,
                               estimated_motor_torque_nm=motor_torque, limited=limited != torque))
        return dict(v=1, type='joint_feedback_preview', sent=False, actuation_enabled=False,
                    source='simulation' if state.get('demo') else 'rdk_socketcan',
                    model='independent_transmission_ideal_lossless', joints=result,
                    note='一次性计算预览；未下发，不含真实摩擦补偿、实时调度或人体输出验证。')
