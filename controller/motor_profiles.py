"""24 V catalog references; not measured limits or a thermal protection model.

Official English catalog, cover revision 2026.11.16, pages 2–4 and 6–7.
The classic CAN reply truncates the model: series matching is explicit in UI.
"""
import re

CATALOG_URL = 'https://hightorque.cn/en/wp-content/uploads/2026/11/E-20261113新模组产品手册-双A5-横板-英文.pdf'
PROFILES = {
    '3532': dict(rated_torque_nm=.6, stall_torque_nm=3.9, rated_speed_rpm=60, no_load_speed_rpm=390, pages='2'),
    '4530': dict(rated_torque_nm=2, stall_torque_nm=13, rated_speed_rpm=40, no_load_speed_rpm=155, pages='3–4'),
    '5036': dict(rated_torque_nm=6, stall_torque_nm=28, rated_speed_rpm=50, no_load_speed_rpm=80, pages='6–7'),
}


def profile_for(node):
    model = str(node.get('model', '')).upper()
    # Only the observed truncated response or the catalog's 02 variants.
    match = re.fullmatch(r'(?:HTDW[-_])?(3532|4530|5036)(?:_0|[-_]02(?:[-_](?:DNE|CNE))?(?:[-_]S2)?)', model)
    if not match:
        return None
    series = match.group(1)
    if series == '3532' and 'CNE' in model:
        return None
    return dict(PROFILES[series], series=series, voltage_v=24, revision='2026.11.16',
                source_url=CATALOG_URL, match='series', model_complete=node.get('model_complete', False))
