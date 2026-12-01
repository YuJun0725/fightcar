"""仿真场景、示例传感器及只在内存中合并的机器人参数。"""

from copy import deepcopy
import json
import math
from pathlib import Path

from fightcar.config import load_config as load_robot, validate_config

ROOT = Path(__file__).resolve().parents[2]
CLIMB_SCENARIOS = {'climb-angled': 0, 'climb-rear-angled': 180}


def angled_config(cfg, scenario, angle):
    """仅改变指定专项场景的初始姿态；正角向左，负角向右。"""
    _angle(angle, '登台起始偏角')
    if scenario not in CLIMB_SCENARIOS or not -90 <= angle <= 90:
        raise ValueError('起始偏角须在 -90～90 度之间，且使用斜角登台场景')
    result = deepcopy(cfg)
    result['scenarios'][scenario]['start'][2] = CLIMB_SCENARIOS[scenario] + angle
    return result


def _angle(value, label):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(label + ' 必须为有限角度（度）')


def merge(base, update):
    result = deepcopy(base)
    for key, value in update.items():
        if isinstance(value, dict) and isinstance(result.get(key), dict):
            result[key] = merge(result[key], value)
        else:
            result[key] = deepcopy(value)
    return result


def push_rotation_config(cfg):
    """只用于仿真的偏心接触转动；不代表实测力学参数。"""
    options = cfg.get('push_rotation', {})
    if not isinstance(options, dict):
        raise ValueError('push_rotation 必须为配置对象')
    result = dict(enabled=True, gain=1.0, max_turn_deg_per_m=180.0)
    result.update(options)
    if type(result['enabled']) is not bool:
        raise ValueError('push_rotation.enabled 必须为 true 或 false')
    for key in ('gain', 'max_turn_deg_per_m'):
        value = result[key]
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError('push_rotation.' + key + ' 必须为大于零的有限数值')
    return result


def random_layout_config(cfg):
    """旧配置保持固定布局；项目默认配置显式开启随机。"""
    options = cfg.get('random_layout', {})
    if not isinstance(options, dict):
        raise ValueError('random_layout 必须为配置对象')
    result = dict(enabled=False, random_yaw=True, edge_clearance_m=.20,
                  block_clearance_m=.20, car_clearance_m=.25, max_attempts=1000)
    result.update(options)
    for key in ('enabled', 'random_yaw'):
        if type(result[key]) is not bool:
            raise ValueError('random_layout.' + key + ' 必须为 true 或 false')
    for key in ('edge_clearance_m', 'block_clearance_m', 'car_clearance_m'):
        value = result[key]
        if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
            raise ValueError('random_layout.' + key + ' 必须为非负有限数值')
    if type(result['max_attempts']) is not int or not 1 <= result['max_attempts'] <= 10000:
        raise ValueError('random_layout.max_attempts 必须为 1～10000 的整数')
    return result


def load(path=None, robot_path=None):
    cfg = json.loads(Path(path or ROOT / 'config/simulation.json').read_text(encoding='utf-8-sig'))
    if cfg['schema_version'] != 1:
        raise ValueError('不支持的仿真配置版本')
    for section in ('arena', 'vehicle', 'sensors', 'camera'):
        for key, value in cfg[section].items():
            if isinstance(value, str):
                continue
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError(section + '.' + key + ' 必须为有限数值')
            if key.endswith('polarity'):
                if value not in (-1, 1):
                    raise ValueError(key + ' 必须为 -1 或 1')
            elif key == 'pitch_deg':
                if not -80 <= value <= 80:
                    raise ValueError('相机俯仰角须在 -80～80 度之间')
            elif value < 0 or (value == 0 and key != 'distance_incidence_power'):
                raise ValueError(section + '.' + key + ' 必须大于零')
    a, v, c = (cfg[k] for k in ('arena', 'vehicle', 'camera'))
    if a['platform_size_m'] >= a['outer_size_m'] or not 10 < c['horizontal_fov_deg'] < 150:
        raise ValueError('场地尺寸或视场角不合理')
    if v['wheelbase_m'] > v['length_m'] or v['track_m'] > v['width_m']:
        raise ValueError('轴距/轮距不能超出车体尺寸')
    # 目前文档能确认的是出发区 50×40cm；未给出独立的车体尺寸上限。
    if v['length_m'] + 2 * v['claw_reach_m'] > .50 or v['width_m'] > .40:
        raise ValueError('示例车辆及支撑爪需能放进 50×40cm 出发区')
    identities, tags = set(), set()
    for b in cfg['blocks']:
        _angle(b.get('yaw_deg', 0.0), 'blocks.yaw_deg')
        if b['id'] in identities or len(b['tag_ids']) != 6 or len(set(b['tag_ids'])) != 6:
            raise ValueError('方块身份和六面标签必须唯一')
        if tags.intersection(b['tag_ids']) or b['size_m'] <= c['tag_size_m']:
            raise ValueError('标签不能重复，标签黑框应小于方块面')
        identities.add(b['id'])
        tags.update(b['tag_ids'])
    for scenario in cfg['scenarios'].values():
        if 'block_ids' in scenario:
            ids = scenario['block_ids']
            if (not isinstance(ids, list) or any(not isinstance(i, str) or i not in identities for i in ids)
                    or len(set(ids)) != len(ids)):
                raise ValueError('scenarios.block_ids 须为不重复的现有方块身份')
        if 'target_yaw_deg' in scenario:
            _angle(scenario['target_yaw_deg'], 'scenarios.target_yaw_deg')
        if 'randomize_blocks' in scenario and type(scenario['randomize_blocks']) is not bool:
            raise ValueError('scenarios.randomize_blocks 必须为 true 或 false')
        from .target_motion import motion_config
        motion_config(cfg, scenario)
    push_rotation_config(cfg)
    random_layout_config(cfg)
    robot = merge(load_robot(robot_path), cfg.get('robot_overrides', {}))
    # 几何相机的实际安装角；仅写入本次仿真内存，实车角度仍需单独填写。
    robot['approach_block']['camera_pitch_deg'] = c.get('pitch_deg', 0)
    validate_config(robot)
    return cfg, robot


def vision_config(cfg):
    """虚拟针孔相机的精确内参；不读写真实相机的标定文件。"""
    c = cfg['camera']
    focal = c['width'] / (2 * math.tan(math.radians(c['horizontal_fov_deg'] / 2)))
    return {
        'schema_version': 1, 'family': c['family'], 'tag_size_m': c['tag_size_m'],
        'block_center_offset_m': None,
        'camera': {'source': 0, 'width': c['width'], 'height': c['height'], 'fps': c['fps'],
                   'calibration': {'image_size': [c['width'], c['height']],
                       'camera_matrix': [[focal, 0, c['width']/2], [0, focal, c['height']/2], [0, 0, 1]],
                       'dist_coeffs': [0, 0, 0, 0, 0]}},
        'detector': {'opencv_threads': 1, 'max_reprojection_error_px': 3.0},
        'position_filter': {'enabled': False},
        'multi_tag_fusion': {'enabled': True, 'min_tags': 2, 'max_spread_m': .08,
            'fallback_to_single': True,
            'blocks': [{'block_id': b['id'], 'tags': [
                {'id': i, 'center_offset_m': [0, 0, -b['size_m']/2 - .0005]}
                for i in b['tag_ids']]} for b in cfg['blocks']]}}
