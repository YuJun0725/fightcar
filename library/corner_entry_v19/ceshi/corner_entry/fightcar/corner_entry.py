"""台下定位、沿边移动、车尾摆正与上台专项。"""

import argparse
from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import signal
from statistics import median
import time

from fightcar import align_test as align
from fightcar import climb_after_align as climb
from fightcar.models import WheelCommand

NAMES = ("low_left", "low_right", "high", "left", "right", "rear")
UNKNOWN, STRAIGHT, TIP, WALL = "待确认", "直边候选", "车头朝台面尖角", "角落车头朝围栏"
END = "疑似直边端部"
STOP = align.STOP
STATUS_PERIOD_S = 0.5


@dataclass
class Frame:
    cm: dict
    gray: tuple
    raw: tuple = ()
    reference_cm: dict = field(default_factory=dict)
    range_status: dict = field(default_factory=dict)


def calibrations(cfg, alignment):
    """每路独立换算。车尾间隙记录需要总间隙才能换成前方物距。"""
    result = {}
    for name in NAMES:
        fallback = alignment["rear_calibration" if name == "rear" else "front_calibration"]
        spec = cfg["calibration_overrides"].get(name, fallback)
        if spec is None:
            raise ValueError(f"{name} 缺少测距标定")
        reference = spec.get("distance_reference", "sensor_cm")
        if reference not in ("sensor_cm", "rear_gap_cm"):
            raise ValueError(f"{name} 距离基准无效")
        if reference == "rear_gap_cm" and name not in ("low_left", "low_right", "high"):
            raise ValueError("车尾间隙标定只适用于前方三路")
        offset = spec.get("distance_offset_cm")
        if reference == "rear_gap_cm" and offset is not None:
            if "points" not in spec:
                raise ValueError(f"{name} 的车尾间隙标定需要测量点")
            align.number(offset, name + " 总间隙", max(p[1] for p in spec["points"]) + .1, 500)
        result[name] = align.converter(spec, name), reference, offset
    return result


def load(path, alignment, ascent, *, speed_override=None):
    cfg = json.loads(path.read_text(encoding="utf-8-sig"))
    if speed_override is not None:
        cfg["forward_speed"] = speed_override
    channels = cfg["adc"]
    if set(channels) != set(NAMES) or any(type(v) is not int or not 0 <= v <= 9 for v in channels.values()):
        raise ValueError("adc 须填写六个测距通道")
    if len(set(channels.values())) != 6 or set(channels.values()) & set(ascent["gray_channels"]):
        raise ValueError("测距通道须互异，并避开灰度通道")
    if (channels["high"], channels["rear"]) != (alignment["front_adc"], alignment["rear_adc"]):
        raise ValueError("前高和车尾通道须与摆正标定一致")
    for key in ("equal_cm", "stable_band_cm", "probe_delta_cm", "probe_max_delta_cm", "probe_mean_change_cm",
                "step_max_cm", "wall_match_cm", "side_near_cm", "far_cm", "front_clearance_cm",
                "side_clearance_cm", "lane_margin_cm", "wall_rise_cm", "wall_drift_cm"):
        align.number(cfg[key], key, .1, 200)
    if not cfg["equal_cm"] < cfg["probe_delta_cm"] < cfg["probe_max_delta_cm"]:
        raise ValueError("复测差值区间须高于对齐容差")
    if not cfg["front_clearance_cm"] < cfg["step_max_cm"] <= cfg["side_near_cm"] < cfg["far_cm"]:
        raise ValueError("前方余量、台阶距离、侧墙距离和远值阈值顺序错误")
    for key in ("turn_speed", "forward_speed"):
        if type(cfg[key]) is not int:
            raise ValueError(f"{key} 须为整数")
        align.number(cfg[key], key, 1, 512)
    if type(cfg["far_lane_steps"]) is not int or not 1 <= cfg["far_lane_steps"] <= 30:
        raise ValueError("far_lane_steps 须为 1～30 的整数")
    for key in ("turn_pulse_s", "drive_pulse_s"):
        align.number(cfg[key], key, .03, .5)
    align.number(cfg["timeout_s"], "定位超时", 2, 180)
    align.number(cfg["pair_bias_cm"], "双前静态偏差", -30, 30)
    for key in ("far_adc_bands", "calibration_overrides"):
        if not isinstance(cfg[key], dict) or set(cfg[key]) - set(NAMES):
            raise ValueError(f"{key} 的键须对应六个探头")
    return cfg


def range_reader(up, cfg, alignment, ascent):
    channels = cfg["adc"]
    convert = calibrations(cfg, alignment)
    bands = {name: align.limits(band, name + " 远处 ADC", 1, 65534)
             for name, band in cfg["far_adc_bands"].items()}
    for name, (lo, hi) in bands.items():
        table, reference, offset = convert[name]
        for adc in range(math.ceil(lo), math.floor(hi) + 1):
            d = table(adc)
            if d is not None and reference == "rear_gap_cm":
                if offset is None:
                    raise ValueError(f"{name} 缺少前距基准，不能确认重叠 ADC 区间为远值")
                d = offset - d
            if d is not None and d < cfg["far_cm"]:
                raise ValueError(f"{name} 的远值 ADC 段与已有近距标定冲突")

    def read():
        start = time.monotonic()
        adc = up.ADC_Get_All_Channel()
        raw = tuple(adc[channels[name]] for name in NAMES)
        gray = tuple(adc[i] for i in ascent["gray_channels"])
        if time.monotonic() - start > climb.MOTION_SAMPLE_LIMIT_S:
            raise TimeoutError("读取六路测距超时")
        cm, references, statuses = {}, {}, {}
        for name, value in zip(NAMES, raw):
            if type(value) is not int or not 0 <= value <= 65535:
                raise ValueError(f"{name} ADC 无效")
            table, reference, offset = convert[name]
            measured = table(value)
            d = measured
            status = "标定范围外"
            if measured is not None:
                status = "已标定" if name in cfg["calibration_overrides"] else "沿用旧标定"
                if reference == "rear_gap_cm":
                    references[name] = measured
                    d = offset - measured if offset is not None else None
                    status = "已标定" if d is not None else "缺前距基准"
            elif name in bands and bands[name][0] <= value <= bands[name][1]:
                d = math.inf
                status = "已确认远值"
            cm[name] = d
            statuses[name] = status
        return Frame(cm, gray, raw, references, statuses)
    return read


def finite(d):
    return d is not None and math.isfinite(d)


def far(d, cfg):
    return d is not None and d >= cfg["far_cm"]


def pair(cm, cfg):
    a, b = cm["low_left"], cm["low_right"]
    if finite(a) and finite(b):
        return (a + b) / 2, b - a - cfg["pair_bias_cm"]
    return None


def distance_text(value):
    if value is None:
        return "未知"
    return f"{value:.2f}cm" if finite(value) else "远"


def pair_status(cm, cfg):
    p = pair(cm, cfg)
    delta = "不可比较" if p is None else f"{p[1]:+.2f}cm"
    state = "读数不完整" if p is None else "齐平" if abs(p[1]) <= cfg["equal_cm"] else "未齐平"
    return (f"左前(ADC{cfg['adc']['low_left']})={distance_text(cm['low_left'])} "
            f"右前(ADC{cfg['adc']['low_right']})={distance_text(cm['low_right'])} | "
            f"差(右-左-偏置)={delta} / 容差±{cfg['equal_cm']:g}cm [{state}]")


def search_status(cm, cfg):
    kind = classify(cm, cfg)
    detail = f"候选={kind}"
    p = pair(cm, cfg)
    if kind == UNKNOWN and p is not None and abs(p[1]) <= cfg["equal_cm"]:
        detail += (f"，双前已齐平，其余条件未满足：前高={distance_text(cm['high'])} "
                   f"左侧={distance_text(cm['left'])} 右侧={distance_text(cm['right'])} "
                   f"后={distance_text(cm['rear'])}")
    return detail


def other_ranges(cm, cfg):
    return " ".join(f"{label}(ADC{cfg['adc'][name]})={distance_text(cm[name])}"
                    for name, label in (("high", "前高"), ("left", "左侧"),
                                        ("right", "右侧"), ("rear", "后")))


def reference_pair(frame):
    """同一组车尾间隙表上的左右差，用于停稳标定诊断。"""
    a, b = (frame.reference_cm.get(name) for name in ("low_left", "low_right"))
    return a - b if finite(a) and finite(b) else None


def require_distance_origins(cfg, alignment):
    missing = [name for name, (_, reference, offset) in calibrations(cfg, alignment).items()
               if reference == "rear_gap_cm" and offset is None]
    if missing:
        raise ValueError("定位运动需要补齐前距基准 distance_offset_cm：" + "、".join(missing))


def alignment_reading(frame, alignment, curve):
    """历史正对参考和使用采集该曲线时的厘米标定。"""
    if frame.raw:
        front_adc = frame.raw[NAMES.index("high")]
        rear_adc = frame.raw[NAMES.index("rear")]
        front = align.converter(alignment["front_calibration"], "旧前标定")(front_adc)
        rear = align.converter(alignment["rear_calibration"], "旧后标定")(rear_adc)
    else:
        front, rear = frame.cm["high"], frame.cm["rear"]
    return curve.read(front if finite(front) else None, rear if finite(rear) else None, None)


def classify(cm, cfg):
    a, b = cm["low_left"], cm["low_right"]
    left, right = cm["left"], cm["right"]
    # 一只前低已越过直边端部，另一只还看得到台阶：只允许寻边，不能直接交接冲台。
    if (far(cm["high"], cfg) and finite(cm["rear"]) and cm["rear"] <= cfg["side_near_cm"]
            and None not in (left, right) and finite(min(left, right)) and far(max(left, right), cfg)
            and min(left, right) < cfg["far_cm"]
            and max(left, right) - min(left, right) > cfg["wall_match_cm"]
            and ((finite(a) and a <= cfg["step_max_cm"] and far(b, cfg))
                 or (finite(b) and b <= cfg["step_max_cm"] and far(a, cfg)))):
        return END
    p = pair(cm, cfg)
    if p is None or abs(p[1]) > cfg["equal_cm"]:
        return UNKNOWN
    near = [finite(d) and d <= cfg["side_near_cm"] for d in (left, right)]
    distant = [far(d, cfg) for d in (left, right)]
    if far(cm["high"], cfg) and max(cm["low_left"], cm["low_right"]) <= cfg["step_max_cm"]:
        if all(near):
            return TIP
        if any(distant) and all(d is not None and d > cfg["side_clearance_cm"] for d in (left, right)):
            return STRAIGHT
    if (finite(cm["high"]) and max(cm["high"], p[0]) <= cfg["side_near_cm"]
            and abs(cm["high"] - p[0]) <= cfg["wall_match_cm"]
            and far(cm["rear"], cfg) and ((near[0] and distant[1]) or (near[1] and distant[0]))):
        return WALL
    return UNKNOWN


class Navigator:
    def __init__(self, cfg, ascent, read, apply, *, clock=time.monotonic, sleep=time.sleep, log=print):
        self.cfg, self.ascent, self.read, self.apply = cfg, ascent, read, apply
        self.clock, self.sleep, self.log = clock, sleep, log
        self.deadline = None
        self.started = clock()
        self.last_status = -math.inf
        self.phase = "起步/静止采样"
        self.searching = False
        self.wall_sensor = None
        self.last_frame = None
        self.still_notes = ""
        self.still_adc = ""

    def report(self, cm, *, detail="", force=False, statuses=None, full=False):
        now = self.clock()
        if not force and now - self.last_status < STATUS_PERIOD_S:
            return
        self.last_status = now
        notes = [detail] if detail else []
        for name, label in (("low_left", "左前"), ("low_right", "右前")):
            if cm[name] is None and statuses and name in statuses:
                notes.append(f"{label}：{statuses[name]}")
        if self.searching and not detail:
            notes.append(search_status(cm, self.cfg))
        if full or self.wall_sensor is not None:
            notes.append(other_ranges(cm, self.cfg))
        suffix = " | " + "；".join(notes) if notes else ""
        self.log(f"[{now - self.started:5.1f}s {self.phase}] {pair_status(cm, self.cfg)}{suffix}")

    def sample(self):
        if self.clock() >= self.deadline:
            raise TimeoutError(f"定位超时，未确认可登台直边；当前阶段：{self.phase}")
        frame = self.read()
        self.last_frame = frame
        self.report(frame.cm, statuses=frame.range_status)
        return frame.cm

    def still(self):
        samples = []
        raw_samples = []
        for _ in range(align.CURVE_WINDOW):
            samples.append(self.sample())
            raw_samples.append(self.last_frame.raw)
            self.sleep(align.PERIOD_S)
        result = {}
        notes = []
        for name in NAMES:
            values = [item[name] for item in samples]
            known = [v for v in values if finite(v)]
            center = median(known) if known else None
            consistent = sum(abs(v - center) <= self.cfg["stable_band_cm"] for v in known)
            if consistent >= len(values) - 1:
                result[name] = center
            elif sum(far(v, self.cfg) for v in values) >= len(values) - 1:
                result[name] = math.inf
            else:
                result[name] = None
                notes.append(f"ADC{self.cfg['adc'][name]}未知：有限{len(known)}/5、"
                             f"稳定{consistent}/5、远{sum(far(v, self.cfg) for v in values)}/5、"
                             f"无效{sum(v is None for v in values)}/5（需4帧一致）")
        self.still_notes = "；".join(notes)
        self.still_adc = ""
        if all(len(raw) == len(NAMES) for raw in raw_samples):
            fields = [f"ADC{self.cfg['adc'][name]}=" + "/".join(str(raw[i]) for raw in raw_samples)
                      for i, name in enumerate(NAMES)]
            self.still_adc = "五帧原始值 " + " ".join(fields)
        return result

    def pulse(self, wheels, seconds):
        ready = None
        requested = self.clock()
        while ready is None or self.clock() - ready < seconds:
            cm = self.sample()
            if min(wheels.left, wheels.right) > 0:
                clear = self.cfg["front_clearance_cm"]
                if any(cm[n] is None or cm[n] <= clear for n in ("high", "low_left", "low_right")):
                    raise ValueError("前方余量不足或未知，停止沿边行驶")
            if self.apply(wheels) and ready is None:
                ready = self.clock()
            if ready is None and self.clock() - requested >= 1:
                raise TimeoutError("轮速发送超时")
            self.sleep(align.PERIOD_S)
        self.stop()
        self.sleep(.12)

    def stop(self):
        start = self.clock()
        while not self.apply(STOP):
            if self.clock() - start >= 1:
                raise TimeoutError("停车发送超时")
            self.sleep(align.PERIOD_S)

    def turn(self, direction, fraction=1.0):
        speed = direction * self.cfg["turn_speed"]
        self.pulse(WheelCommand(speed, -speed), self.cfg["turn_pulse_s"] * fraction)
        return self.still()

    def scan(self, direction, accept, *, phase="搜索直边/角落·连续旋转"):
        """连续转动并逐帧判断，候选命中后停车，返回停稳后的新观测。"""
        self.phase = phase
        speed = direction * self.cfg["turn_speed"]
        wheels = WheelCommand(speed, -speed)
        started = self.clock()
        sent = False
        try:
            while True:
                cycle = self.clock()
                cm = self.sample()
                if sent and accept(cm):
                    break
                sent = self.apply(wheels) or sent
                if not sent and self.clock() - started >= 1:
                    raise TimeoutError("连续搜索轮速发送超时")
                self.sleep(max(0, align.PERIOD_S - (self.clock() - cycle)))
        finally:
            self.stop()
        self.phase = phase + "→停车复核"
        self.report(cm, detail="当帧命中停止条件，停车指令已发完；等待停稳复核", force=True, full=True)
        self.sleep(.12)
        settled = self.still()
        detail = "停稳五帧结果：" + ("仍满足停止条件" if accept(settled) else "不再满足停止条件")
        if self.searching:
            detail += "；" + search_status(settled, self.cfg)
        detail += "；" + self.still_notes if self.still_notes else ""
        self.report(settled, detail=detail, force=True, full=True)
        return settled

    def verify_straight(self, center):
        cfg = self.cfg
        mean, _ = pair(center, cfg)
        self.searching = False
        self.phase = "直边候选/左右短转复核"
        self.report(center, detail="开始左右复扫：短转后停车采样，需要取得反号差值", force=True)

        def failure(cm):
            p = pair(cm, cfg)
            if p is None:
                return "双前距离未知或不是有限距离"
            if not far(cm["high"], cfg):
                return f"前高未判为远值（{distance_text(cm['high'])}）"
            if not all(cm[n] is not None and cm[n] > cfg["side_clearance_cm"] for n in ("left", "right")):
                return (f"侧距未知或≤{cfg['side_clearance_cm']:g}cm："
                        f"左={distance_text(cm['left'])} 右={distance_text(cm['right'])}")
            if abs(p[0] - mean) > cfg["probe_mean_change_cm"]:
                return f"双前平均距离变化 {abs(p[0] - mean):.2f}cm > {cfg['probe_mean_change_cm']:g}cm"
            if abs(p[1]) > cfg["probe_max_delta_cm"]:
                return f"双前差值过大，超过 {cfg['probe_max_delta_cm']:g}cm"
            return ""

        def difference(cm):
            return None if failure(cm) else pair(cm, cfg)[1]

        # 向两侧分别取得可辨且符号相反的差值，再回到双低齐平的位置。
        first_delta = None
        for side, (direction, count) in enumerate(((1, 5), (-1, 11)), 1):
            for index in range(count):
                self.phase = f"直边复核/第{side}侧短转 {index + 1}/{count}"
                cm = self.turn(direction)
                delta = difference(cm)
                if delta is None:
                    self.report(cm, detail="复核失败：" + failure(cm) + "；继续搜索", force=True)
                    return False
                if abs(delta) >= cfg["probe_delta_cm"] and (first_delta is None or first_delta * delta < 0):
                    first_delta = delta
                    self.report(cm, detail="取得复扫所需差值", force=True)
                    break
            else:
                self.report(cm, detail=f"复核失败：未取得所需≥{cfg['probe_delta_cm']:g}cm的差值或反号；继续搜索", force=True)
                return False
        def centered(cm):
            delta = difference(cm)
            return delta is None or abs(delta) <= cfg["equal_cm"]

        cm = self.scan(1, centered, phase="直边复核/旋转回到双前齐平")
        passed = difference(cm) is not None and classify(cm, cfg) == STRAIGHT
        reason = failure(cm) or search_status(cm, cfg)
        self.report(cm, detail="直边复核通过" if passed else "回正复核失败：" + reason, force=True)
        return passed

    def along_wall_heading(self, origin, kind):
        cfg = self.cfg
        direction = 1 if origin["left"] > origin["right"] else -1
        if kind == END:
            direction = 1 if origin["low_left"] < origin["low_right"] else -1
        # 面朝尖角转向时同侧探头跟外墙，正对外墙转向时相反。
        wall_on_left = (direction == 1) == (kind != WALL)
        wall, step = ("left", "right") if wall_on_left else ("right", "left")
        self.wall_sensor = wall
        side_label = "左侧" if wall == "left" else "右侧"
        self.log(f"进入角落沿墙寻向：跟踪{side_label}ADC{cfg['adc'][wall]}，"
                 f"单方向短转寻找墙距先降后升≥{cfg['wall_rise_cm']:g}cm；此阶段不以双前齐平结束")
        self.log("进入角落的判定依据：" + pair_status(origin, cfg) + " | " + other_ranges(origin, cfg))
        if self.still_adc:
            self.log(self.still_adc)
        best = peak = None
        for index in range(48):
            self.phase = f"角落沿墙寻向/单方向短转 {index + 1}/48"
            cm = self.turn(direction, .5)
            d = cm[wall]
            if not far(cm["high"], cfg) or not finite(d) or d > cfg["side_near_cm"]:
                reasons = []
                if not far(cm["high"], cfg):
                    reasons.append("前高未判为远值")
                if not finite(d) or d > cfg["side_near_cm"]:
                    reasons.append(f"{side_label}墙距需为有限值且≤{cfg['side_near_cm']:g}cm")
                detail = "寻向条件未满足：" + "、".join(reasons) + "；重置最低点记录"
                if self.still_notes:
                    detail += "；" + self.still_notes
                self.report(cm, detail=detail, force=True)
                best = peak = None
                continue
            if kind == WALL and abs(d - origin["high"]) > cfg["wall_match_cm"]:
                self.report(cm, detail=f"墙距与起始前高{origin['high']:.2f}cm相差"
                            f"{abs(d - origin['high']):.2f}cm，超过{cfg['wall_match_cm']:g}cm；重置最低点记录",
                            force=True)
                best = peak = None
                continue
            if best is None or d < best[1]:
                best = index, d, (0 if peak is None else peak - d)
            elif min(best[2], d - best[1]) >= cfg["wall_rise_cm"]:
                self.phase = "角落移位/短转回到侧墙最低点"
                for _ in range(index - best[0]):
                    cm = self.turn(-direction, .5)
                if (finite(cm[wall]) and abs(cm[wall] - best[1]) <= cfg["wall_rise_cm"]
                        and far(cm["high"], cfg)
                        and all(cm[n] is not None and cm[n] > cfg["front_clearance_cm"]
                                for n in ("low_left", "low_right"))):
                    self.report(cm, detail="沿墙方向复核通过，准备沿边前进", force=True)
                    return wall, step, cm[wall]
                self.report(cm, detail="回到最低点后复核失败：检查墙距、前高远值及双前余量", force=True)
                break
            self.report(cm, detail=f"跟踪{side_label}：最低{best[1]:.2f}cm，"
                        f"已下降{best[2]:.2f}cm、回升{d-best[1]:.2f}cm，"
                        f"两者均需≥{cfg['wall_rise_cm']:g}cm", force=True)
            peak = d if peak is None else max(peak, d)
        raise ValueError("未能从侧距最低点确认沿墙方向")

    def leave_corner(self, cm, kind):
        cfg = self.cfg
        wall, side, reference = self.along_wall_heading(cm, kind)
        side_names = {"left": "左", "right": "右"}
        self.log(f"沿外围栏前进，{side_names[wall]}侧跟墙，{side_names[side]}侧寻找台阶")
        baseline = None
        far_steps = 0
        side_turn = 1 if side == "left" else -1
        last_side = None
        for index in range(45):
            self.phase = f"角落移位/沿边前进第{index + 1}段"
            cm = self.still()
            if not finite(cm[wall]) or abs(cm[wall] - reference) > cfg["wall_drift_cm"]:
                raise ValueError("侧向墙距变化过大，沿边方向未确认")
            if cm[side] is None or cm["rear"] is None:
                raise ValueError("沿边时侧面或车尾测距未知，停车复测")
            if finite(cm[side]) and cm[side] <= cfg["step_max_cm"]:
                if last_side is not None and abs(cm[side] - last_side) > cfg["wall_drift_cm"]:
                    baseline, far_steps = None, 0
                last_side = cm[side]
                if finite(cm["rear"]):
                    far_steps = 0
                    if baseline is None:
                        baseline = cm["rear"]
                    elif cm["rear"] - baseline >= cfg["lane_margin_cm"]:
                        return side_turn
                elif far_steps >= cfg["far_lane_steps"]:
                    self.log("后距已超量程，按连续有效侧距行进段结束寻边，准备双低复核")
                    return side_turn
                else:
                    far_steps += 1
            elif baseline is not None or far_steps:
                raise ValueError("沿边复核期间丢失台阶或后距，停车")
            speed = cfg["forward_speed"]
            self.pulse(WheelCommand(speed, speed), cfg["drive_pulse_s"])
        raise ValueError("沿边后未取得连续台阶回波和足够的车尾距离增量")

    def locate(self):
        self.deadline = self.clock() + self.cfg["timeout_s"]
        side_turn = None
        try:
            cm = self.still()
            detail = "起步五帧汇总：" + search_status(cm, self.cfg)
            if self.still_notes:
                detail += "；" + self.still_notes
            self.report(cm, detail=detail, force=True, full=True)
            while True:
                kind = classify(cm, self.cfg)
                if kind == STRAIGHT and self.verify_straight(cm):
                    self.log("双前低左右复扫通过，已找到直边")
                    return
                if side_turn is None and kind in (TIP, WALL, END):
                    self.searching = False
                    self.log(kind)
                    side_turn = self.leave_corner(cm, kind)
                    self.wall_sensor = None
                    self.log("已驶入直边走廊，重新确认台阶")
                self.log("连续自转搜索，实时比较六路测距")
                self.searching = True
                def candidate(value):
                    result = classify(value, self.cfg)
                    return result == STRAIGHT if side_turn is not None else result != UNKNOWN

                cm = self.scan(side_turn or 1, candidate)
        finally:
            self.stop()


def run_course(cfg, alignment, ascent, curve, read, apply, *, locate_only=False,
               clock=time.monotonic, sleep=time.sleep, log=print):
    require_distance_origins(cfg, alignment)
    sign = climb.straight_command_sign(alignment, ascent)

    def nav_apply(wheels):
        return apply(WheelCommand(sign * wheels.left, sign * wheels.right))

    navigator = Navigator(cfg, ascent, read, nav_apply, clock=clock, sleep=sleep, log=log)

    def facing_rear(cm):
        p = pair(cm, cfg)
        facing_wall = (p is not None and finite(cm["high"]) and abs(p[1]) <= cfg["equal_cm"]
                       and abs(p[0] - cm["high"]) <= cfg["wall_match_cm"])
        side_clear = all(cm[n] is not None and cm[n] > cfg["side_clearance_cm"] for n in ("left", "right"))
        return facing_wall and side_clear and finite(cm["rear"]) and cm["rear"] <= cfg["step_max_cm"]

    def rear_alignment():
        frame = read()
        if facing_rear(frame.cm):
            result = alignment_reading(frame, alignment, curve)
            detail = ("距离和暂不可比较：等待五帧或超出旧参考曲线范围" if result.difference is None else
                      f"旧标定距离和偏差={result.difference:+.2f}cm / 容差±{curve.tolerance:g}cm")
        else:
            result = curve.read(None, None, None)
            detail = ("车尾朝台条件未满足：前高=" + distance_text(frame.cm["high"])
                      + " 后=" + distance_text(frame.cm["rear"]))
        navigator.report(frame.cm, detail=detail, statuses=frame.range_status)
        return result

    def retreat_sample():
        frame = read()
        front, rear = frame.cm["high"], frame.cm["rear"]
        return front if finite(front) else None, rear if finite(rear) else None, frame.gray

    try:
        navigator.locate()
        log("寻找车尾朝台、车头朝外围栏的位置")
        navigator.searching = False
        navigator.deadline = clock() + alignment["timeout_s"]
        while not facing_rear(navigator.scan(1, facing_rear, phase="车尾摆正/连续旋转寻找朝向")):
            pass
        navigator.phase = "车尾摆正/历史距离和复核"
        result = align.spin_until_aligned(
            rear_alignment, apply, (-curve.tolerance, curve.tolerance), alignment["spin_speed"],
            alignment["timeout_s"], clock=clock, sleep=sleep, curve=curve)
        log(f"车尾摆正并停稳，参考和偏差 {result.difference:+.1f} cm")
        if not locate_only:
            gray = climb.run(lambda: read().gray, None, apply, alignment, ascent, curve,
                             read_retreat=retreat_sample, clock=clock, sleep=sleep, log=log)
            log(f"上台灰度复核通过：{gray}")
    finally:
        navigator.stop()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path("config/corner_entry.json"))
    parser.add_argument("--align-config", type=Path, default=Path("config/align_test.json"))
    parser.add_argument("--climb-config", type=Path, default=Path("config/climb_after_align.json"))
    parser.add_argument("--speed", type=int, help="本次沿边前进控制值（1～512），测量模式只读")
    parser.add_argument("--hardware", action="store_true", help="使用实车，车从台下开始")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--measure", action="store_true", help="只读六路 ADC、距离和单帧候选")
    modes.add_argument("--locate-only", action="store_true", help="移到直边、车尾摆正后停车")
    parser.add_argument("--climb-speed", type=int, help="覆盖已有冲台控制值")
    args = parser.parse_args()
    if not args.hardware:
        parser.print_help()
        return 0
    try:
        alignment = align.load(args.align_config)
        ascent = climb.load(args.climb_config, climb_speed_override=args.climb_speed)
        cfg = load(args.config, alignment, ascent, speed_override=args.speed)
        if not args.measure:
            require_distance_origins(cfg, alignment)
        curve = align.RearAlignmentCurve(alignment["rear_alignment_curve"])
        from uptech import UpTech

        for sig in (signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, align.interrupt)
        up = UpTech()
        with align.sensor_inputs(up, alignment):
            read = range_reader(up, cfg, alignment, ascent)
            if args.measure:
                while True:
                    frame = read()
                    fields = []
                    for name, raw in zip(NAMES, frame.raw):
                        d = frame.cm[name]
                        value = frame.range_status[name] if d is None else "远" if math.isinf(d) else f"{d:.1f}cm"
                        fields.append(f"{name}(ADC{cfg['adc'][name]})={raw}/{value}")
                    delta = reference_pair(frame)
                    detail = "" if delta is None else f" · 双前同距偏差 {delta:+.1f}cm"
                    print("  ".join(fields), "· 单帧", classify(frame.cm, cfg), detail, flush=True)
                    time.sleep(.2)
            print(f"定位按六路测距判断 · 沿边前进控制值 {cfg['forward_speed']}，"
                  f"局部转向控制值 {cfg['turn_speed']}", flush=True)
            print(f"双前容差±{cfg['equal_cm']:g}cm，差值偏置{cfg['pair_bias_cm']:+g}cm；"
                  f"每{STATUS_PERIOD_S:g}秒输出双前距离及状态，关键事件立即输出。"
                  "未知不等于远；灰度不参与定位。", flush=True)
            with align.drive_output(up, alignment) as apply:
                run_course(cfg, alignment, ascent, curve, read, apply, locate_only=args.locate_only,
                           log=lambda line: print(line, flush=True))
        return 0
    except KeyboardInterrupt:
        return 130
    except (OSError, RuntimeError, ValueError, TypeError, KeyError, IndexError, ImportError) as error:
        print(f"角落上台专项结束 · {error}", flush=True)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
