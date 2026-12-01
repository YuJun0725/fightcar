"""使用标准库 JSON，兼容 Ubuntu Python 3.8；启动硬件前校验参数。"""

import json
import math
from pathlib import Path


def default_path():
    package_root = Path(__file__).resolve().parents[1]
    # 完整仓库为 src/fightcar，部署包为 fightcar。
    for root in (package_root, package_root.parent):
        path = root / "config" / "robot.json"
        if path.is_file():
            return path
    return package_root / "config" / "robot.json"


def _keys(value, names, label, optional=""):
    required, allowed = set(names.split()), set((names + " " + optional).split())
    if not isinstance(value, dict) or not required <= set(value) <= allowed:
        raise ValueError("{} 字段不匹配，必需：{}；可选：{}".format(label, names or "无", optional or "无"))


def _integer(value, low, high, label):
    if type(value) is not int or not low <= value <= high:
        raise ValueError("{} 必须为 {}～{} 的整数".format(label, low, high))


def _positive(value, label):
    if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
        raise ValueError(label + " 必须为正的有限数值")


def _array(value, length, low, high, label, unique=False):
    if not isinstance(value, list) or len(value) != length:
        raise ValueError("{} 需要 {} 项".format(label, length))
    for item in value:
        _integer(item, low, high, label)
    if unique and len(set(value)) != length:
        raise ValueError(label + " 不得重复")


def distance_filter_config(sensors):
    """旧板端配置没有此项时保持不滤波；新配置允许仅填写要改的字段。"""
    options = sensors.get("distance_filter", {})
    _keys(options, "", "sensors.distance_filter", "method window alpha reset_after_s")
    result = dict(method="none", window=3, alpha=0.7, reset_after_s=0.25)
    result.update(options)
    if result["method"] not in ("none", "median", "mean", "ema"):
        raise ValueError("distance_filter.method 必须是 none/median/mean/ema")
    _integer(result["window"], 1, 31, "distance_filter.window")
    if result["method"] == "median" and result["window"] % 2 == 0:
        raise ValueError("中值滤波窗口必须是奇数")
    _positive(result["alpha"], "distance_filter.alpha")
    if result["alpha"] > 1:
        raise ValueError("distance_filter.alpha 不能大于 1")
    _positive(result["reset_after_s"], "distance_filter.reset_after_s")
    return result


def climb_alignment_config(config):
    """围栏测距扫描精调；只需现有 ADC，旧配置保持关闭。"""
    defaults = dict(enabled=False, scan_speed=70, seek_speed=20, drop_ratio=0.04,
                    peak_drop_adc=1.0, min_span_adc=8.0, settle_s=0.12, timeout_s=18.0)
    options = config.get('climb_alignment', {})
    _keys(options, '', 'climb_alignment', ' '.join(defaults))
    cfg = dict(defaults, **options)
    if type(cfg['enabled']) is not bool:
        raise ValueError('climb_alignment.enabled 必须为 true/false')
    for key in ('scan_speed', 'seek_speed'):
        _integer(cfg[key], 1, 1023, 'climb_alignment.' + key)
    for key in ('drop_ratio', 'peak_drop_adc', 'min_span_adc', 'settle_s', 'timeout_s'):
        _positive(cfg[key], 'climb_alignment.' + key)
    if not 0 < cfg['drop_ratio'] < .5 or cfg['seek_speed'] > cfg['scan_speed']:
        raise ValueError('精调下降比例须小于0.5，寻峰速度不能超过扫描速度')
    if cfg['min_span_adc'] <= cfg['peak_drop_adc'] or cfg['timeout_s'] <= 3*cfg['settle_s']:
        raise ValueError('精调测距变化须大于峰值容差，超时须覆盖停车采样')
    return cfg


def validate_config(config):
    _keys(config, "schema_version drive support sensors climb runtime", "配置", "approach_block follow_block edge_avoidance platform_entry push_block climb_alignment")
    climb_alignment_config(config)
    entry = config.get('platform_entry', {})
    _keys(entry, '', 'platform_entry', 'speed timeout_s clearance_s')
    _integer(entry.get('speed', 120), 1, 1023, 'platform_entry.speed')
    _positive(entry.get('timeout_s', 4.0), 'platform_entry.timeout_s')
    clearance = entry.get('clearance_s', 0.0)
    if (type(clearance) not in (int, float) or not math.isfinite(clearance)
            or not 0 <= clearance < entry.get('timeout_s', 4.0)):
        raise ValueError('platform_entry.clearance_s 须为非负数且小于清边总超时')
    approach_config(config)
    follow_config(config)
    push_config(config)
    edge_avoidance_config(config)
    if type(config["schema_version"]) is not int or config["schema_version"] != 1:
        raise ValueError("不支持的 schema_version")
    drive, support, sensors = (config[k] for k in ("drive", "support", "sensors"))
    _keys(drive, "left_id right_id reverse refresh_s", "drive")
    _array([drive["left_id"], drive["right_id"]], 2, 1, 253, "驱动器 ID", True)
    if type(drive["reverse"]) is not bool:
        raise ValueError("drive.reverse 必须为 true/false")
    _positive(drive["refresh_s"], "drive.refresh_s")
    _keys(support, "ids speed command_gap_s poses", "support")
    _array(support["ids"], 4, 1, 253, "支撑爪 ID", True)
    if set(support["ids"]) & {drive["left_id"], drive["right_id"]}:
        raise ValueError("支撑爪与轮电机不能共用 ID")
    _integer(support["speed"], 1, 1023, "支撑爪速度")
    _positive(support["command_gap_s"], "support.command_gap_s")
    _keys(support["poses"], "stowed front rear", "support.poses")
    for name, values in support["poses"].items():
        _array(values, 4, 0, 1023, "support.poses." + name)
    _keys(sensors, "photo_channels distance_channels wall_thresholds gray_channels "
          "gray_on gray_off photo_active_level confirm_s", "sensors", "distance_filter edge_photo")
    distance_filter_config(sensors)
    _array(sensors["photo_channels"], 4, 0, 7, "光电 IO 通道", True)
    edge_photo_config(sensors)
    _array(sensors["distance_channels"], 4, 0, 9, "测距 ADC 通道", True)
    _array(sensors["gray_channels"], 2, 0, 9, "灰度 ADC 通道", True)
    if set(sensors["distance_channels"]) & set(sensors["gray_channels"]):
        raise ValueError("灰度与测距不能共用 ADC 通道")
    for key, length in (("wall_thresholds", 4), ("gray_on", 2), ("gray_off", 2)):
        _array(sensors[key], length, 0, 65535, "sensors." + key)
    if any(off >= on for off, on in zip(sensors["gray_off"], sensors["gray_on"])):
        raise ValueError("每路灰度 gray_off 必须小于 gray_on")
    _integer(sensors["photo_active_level"], 0, 1, "photo_active_level")
    _positive(sensors["confirm_s"], "confirm_s")
    climb = config["climb"]
    _keys(climb, "search_speed align_speed approach_speed climb_speed locate_timeout_s "
          "align_timeout_s prepare_s approach_s lift_leading_s retract_s lift_trailing_s "
          "settle_s verify_timeout_s", "climb")
    for key, value in climb.items():
        if key.endswith("speed"):
            _integer(value, 1, 1023, "climb." + key)
        else:
            _positive(value, "climb." + key)
    runtime = config["runtime"]
    _keys(runtime, "period_s max_sensor_age_s max_run_s telemetry_s", "runtime")
    for key, value in runtime.items():
        _positive(value, "runtime." + key)
    if climb["verify_timeout_s"] <= sensors["confirm_s"]:
        raise ValueError("verify_timeout_s 必须大于 confirm_s")
    return config


def load_config(path=None):
    path = Path(path) if path is not None else default_path()
    return validate_config(json.loads(path.read_text(encoding="utf-8-sig")))


def approach_config(config):
    """靠近任务独立参数；目标名单为空时仅允许模拟。"""
    defaults = dict(target_ids=[], stop_distance_m=0.35, camera_pitch_deg=0.0, lock_frames=3,
                    aligned_frames=3, align_enter_deg=3.0, align_exit_deg=6.0,
                    search_speed=100, forward_speed=180, min_forward_speed=60,
                    turn_speed=100, forward_gain=400.0, turn_gain=4.0,
                    max_frame_age_s=0.3, lost_timeout_s=2.0, search_timeout_s=15.0)
    options = config.get("approach_block", {})
    _keys(options, "", "approach_block", " ".join(defaults))
    cfg = dict(defaults, **options)
    pitch = cfg['camera_pitch_deg']
    if type(pitch) not in (int, float) or not math.isfinite(pitch) or not -80 <= pitch <= 80:
        raise ValueError('approach_block.camera_pitch_deg 必须在 -80～80 度之间（向下为正）')
    ids = cfg["target_ids"]
    if (not isinstance(ids, list) or any(not isinstance(v, str) or not v.strip() for v in ids)
            or len(ids) != len(set(ids))):
        raise ValueError("approach_block.target_ids 必须为不重复的目标身份字符串列表")
    for key in ("lock_frames", "aligned_frames"):
        _integer(cfg[key], 1, 30, key)
    for key in ("search_speed", "forward_speed", "min_forward_speed", "turn_speed"):
        _integer(cfg[key], 1, 1023, key)
    for key in ("stop_distance_m", "align_enter_deg", "align_exit_deg", "forward_gain",
                "turn_gain", "max_frame_age_s", "lost_timeout_s", "search_timeout_s"):
        _positive(cfg[key], key)
    if not cfg["align_enter_deg"] < cfg["align_exit_deg"] < 90:
        raise ValueError("对准角阈值需满足 0 < enter < exit < 90")
    if cfg["min_forward_speed"] > cfg["forward_speed"]:
        raise ValueError("最小前进控制值不能大于最大值")
    if cfg["lost_timeout_s"] <= cfg["max_frame_age_s"]:
        raise ValueError("lost_timeout_s 必须大于 max_frame_age_s")
    return cfg


def follow_config(config):
    """共用靠近任务的目标名单、机位、搜索/失视参数，跟随运动参数独立。"""
    defaults = dict(distance_m=0.50, deadband_m=0.04, resume_margin_m=0.02,
                    min_distance_m=0.20, forward_speed=200, reverse_speed=120,
                    min_speed=40, distance_gain=800.0, turn_speed=100, turn_gain=4.0,
                    turn_deadband_deg=2.0, align_enter_deg=5.0, align_exit_deg=20.0)
    options = config.get('follow_block', {})
    _keys(options, '', 'follow_block', ' '.join(defaults))
    cfg = dict(approach_config(config), **dict(defaults, **options))
    for key in ('forward_speed', 'reverse_speed', 'min_speed', 'turn_speed'):
        _integer(cfg[key], 1, 1023, 'follow_block.' + key)
    for key in ('distance_m', 'deadband_m', 'resume_margin_m', 'min_distance_m',
                'distance_gain', 'turn_gain', 'turn_deadband_deg', 'align_enter_deg', 'align_exit_deg'):
        _positive(cfg[key], 'follow_block.' + key)
    if cfg['min_speed'] > min(cfg['forward_speed'], cfg['reverse_speed']):
        raise ValueError('跟随最小速度不能超过前进/后退限速')
    if not cfg['turn_deadband_deg'] < cfg['align_enter_deg'] < cfg['align_exit_deg'] < 90:
        raise ValueError('跟随角度须满足 0 < deadband < enter < exit < 90')
    if cfg['min_distance_m'] >= cfg['distance_m'] - cfg['deadband_m'] - cfg['resume_margin_m']:
        raise ValueError('跟随最小距离须小于后退起步距离')
    return cfg


def push_config(config):
    """推行可单独启用；距离由相机/车头/方块几何标定，不是接触传感器。"""
    defaults = dict(enabled=False, close_speed=70, push_speed=100, turn_speed=25,
                    turn_gain=2.0, contact_distance_m=0.135, contact_tolerance_m=0.025,
                    block_size_m=0.15, contact_release_margin_m=0.015, steer_deadband_deg=1.0,
                    contact_frames=3, max_lateral_m=0.05, max_angle_deg=15.0,
                    timeout_s=25.0, retreat_speed=120, retreat_s=0.9,
                    retreat_timeout_s=3.0, clear_s=0.2)
    options = config.get('push_block', {})
    _keys(options, '', 'push_block', ' '.join(defaults))
    cfg = dict(defaults, **options)
    if type(cfg['enabled']) is not bool:
        raise ValueError('push_block.enabled 必须为 true/false')
    for key in ('close_speed', 'push_speed', 'turn_speed', 'retreat_speed'):
        _integer(cfg[key], 1, 1023, 'push_block.' + key)
    _integer(cfg['contact_frames'], 1, 30, 'push_block.contact_frames')
    for key in ('turn_gain', 'contact_distance_m', 'contact_tolerance_m', 'block_size_m',
                'contact_release_margin_m', 'max_lateral_m',
                'max_angle_deg', 'timeout_s', 'retreat_s', 'retreat_timeout_s', 'clear_s'):
        _positive(cfg[key], 'push_block.' + key)
    if cfg['contact_tolerance_m'] >= cfg['contact_distance_m']:
        raise ValueError('接触距离容差必须小于接触距离')
    deadband = cfg['steer_deadband_deg']
    if (type(deadband) not in (int, float) or not math.isfinite(deadband)
            or not 0 <= deadband < cfg['max_angle_deg']):
        raise ValueError('steer_deadband_deg 须大于等于0且小于 max_angle_deg')
    if cfg['enabled'] and push_contact_bounds(cfg)[2] >= approach_config(config)['stop_distance_m']:
        raise ValueError('靠近停车距离须大于旋转方块的接触范围及脱离余量')
    if cfg['max_angle_deg'] >= 45 or cfg['turn_speed'] >= min(cfg['close_speed'], cfg['push_speed']):
        raise ValueError('推行偏角须小于45度，转向修正须小于前进速度')
    if cfg['retreat_timeout_s'] <= cfg['retreat_s'] + cfg['clear_s']:
        raise ValueError('退回超时须覆盖后退和恢复确认时间')
    return cfg


def push_contact_bounds(cfg):
    """方块任意水平朝向的接触范围，不要求视觉提供面法线。

    正方形沿推行方向的半宽介于边长/2和半对角线之间；前保险杠须覆盖接触点。
    contact_distance_m 是正对面时的标定基准，容差/侧移上限仍需实车核验。
    """
    rotation_extra = cfg['block_size_m'] * (math.sqrt(2) - 1) / 2
    near = cfg['contact_distance_m'] - cfg['contact_tolerance_m']
    enter = cfg['contact_distance_m'] + rotation_extra + cfg['contact_tolerance_m']
    return near, enter, enter + cfg['contact_release_margin_m']


def edge_photo_config(sensors):
    """顺序：左前、右前、右后、左后；旧登台配置可缺省，靠近任务必须配置。"""
    cfg = sensors.get("edge_photo")
    if cfg is None:
        return None
    _keys(cfg, "channels active_level", "sensors.edge_photo")
    _array(cfg["channels"], 4, 0, 7, "边缘光电 IO 通道", True)
    _integer(cfg["active_level"], 0, 1, "边缘光电触发电平")
    if set(cfg["channels"]) & set(sensors["photo_channels"]):
        raise ValueError("边缘光电与低位光电不能共用IO通道")
    return cfg


def edge_avoidance_config(config):
    defaults = dict(speed=150, turn_speed=150, retreat_s=0.4, advance_s=0.4,
                    turn_s=0.3, clear_s=0.2, timeout_s=4.0, max_attempts=3)
    options = config.get("edge_avoidance", {})
    _keys(options, "", "edge_avoidance", " ".join(defaults))
    cfg = dict(defaults, **options)
    for key in ("speed", "turn_speed"):
        _integer(cfg[key], 1, 1023, "edge_avoidance." + key)
    _integer(cfg["max_attempts"], 1, 20, "edge_avoidance.max_attempts")
    for key in ("retreat_s", "advance_s", "turn_s", "clear_s", "timeout_s"):
        _positive(cfg[key], "edge_avoidance." + key)
    if cfg["timeout_s"] <= max(cfg["retreat_s"], cfg["advance_s"]) + cfg["turn_s"] + cfg["clear_s"]:
        raise ValueError("edge_avoidance.timeout_s 太短，需覆盖避让动作和稳定确认时间")
    return cfg
