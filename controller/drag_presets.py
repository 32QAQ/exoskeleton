"""Reviewed bilateral joint presets, independent of temporary manual tuning."""
import copy
import json
from pathlib import Path

PRESETS = json.loads((Path(__file__).parent / 'config/free-drag-presets.json').read_text(encoding='utf-8'))['joints']


def preset_for(key, node, joint=None):
    for name, preset in PRESETS.items():
        model = preset['model']
        if (key[0] == preset['port'] and key[1] in preset['ids']
                and (joint is None or joint.split('_', 1)[-1] == name)
                and node.get('model') == model['model_name']):
            return copy.deepcopy(model)
    return None


def follow_targets(state, config, scope):
    if scope not in ('left', 'right', 'both'):
        raise ValueError('请选择左臂、右臂或双臂')
    if not state.get('connected') or state.get('demo') or not state.get('allow_control'):
        raise ValueError('自动减阻需要真实电机连接和控制权限')
    targets = []
    for name, mapping in config['joints'].items():
        if scope != 'both' and not name.startswith(scope + '_'):
            continue
        key = mapping['port'], mapping['motor_id']
        nodes = [n for n in state['nodes'] if (n['port'], n['id']) == key and n.get('online')]
        if not nodes:
            continue
        if len(nodes) != 1 or not preset_for(key, nodes[0], name):
            raise ValueError('%s / ID %s 与固定减阻参数的关节位置、ID 或型号不匹配' % (name, key[1]))
        targets.append(dict(port=key[0], id=key[1]))
    return targets
