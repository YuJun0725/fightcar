"""Single-enemy bbox confirmation/association and approach; no hardware or YOLO imports."""
from dataclasses import dataclass
import math

from fightcar.control.safety import MAX_WHEEL_SPEED
from fightcar.models import WheelCommand

STOP = WheelCommand()


@dataclass(frozen=True)
class CarFrame:
    key: tuple
    timestamp: float
    boxes: tuple  # normalized (x1,y1,x2,y2,confidence)


class CarApproach:
    def __init__(self, config, *, push_through=False):
        self.push_through = push_through
        self.cfg = config
        self.phase = 'WAIT_VISION'
        self.reference = None
        self.key = None
        self.last_frame_at = None
        self.hits = self.arrival_hits = 0
        self.near_align = False
        self.missing_since = None
        self.search_state, self.search_at = 'turn', None
        self.previous = STOP
        self.command = STOP
        self.detail = '等待新鲜视觉帧'

    @staticmethod
    def center(box):
        return (box[0]+box[2])/2, (box[1]+box[3])/2

    def associated(self, boxes):
        t = self.cfg['target']
        old = self.reference
        x, y = self.center(old)
        area = (old[2]-old[0])*(old[3]-old[1])
        usable = []
        for b in boxes:
            cx, cy = self.center(b)
            ratio = (b[2]-b[0])*(b[3]-b[1])/area
            if (abs(cx-x) <= t['association_x'] and abs(cy-y) <= t['association_y']
                    and 1/t['max_area_ratio'] <= ratio <= t['max_area_ratio']):
                usable.append(b)
        return min(usable, key=lambda b: (math.hypot(self.center(b)[0]-x,
                     self.center(b)[1]-y), -b[4])) if usable else None

    def reset_target(self):
        self.reference = None
        self.hits = self.arrival_hits = 0
        self.near_align = False
        self.missing_since = None

    def search(self, now, ready, frame=None):
        s = self.cfg['search']
        spin = WheelCommand(s['direction']*s['speed'], -s['direction']*s['speed'])
        if s['mode'] == 'continuous':
            self.phase = 'SEARCH'
            return spin, True
        if self.search_state == 'turn' and frame and frame.boxes:
            self.search_state, self.search_at = 'pause', None
            self.phase, self.detail = 'SEARCH_BRAKE', '发现车框，停车等待停稳后的画面'
            return STOP, False
        wanted = spin if self.search_state == 'turn' else STOP
        if self.search_at is None and ready and self.previous == wanted:
            self.search_at = now
        if self.search_state == 'turn':
            if self.search_at is None or now-self.search_at < s['turn_s']:
                self.phase, self.detail = 'SEARCH_TURN', '分段转动，发现车框即停车'
                return spin, False
            self.search_state, self.search_at = 'pause', None
        # Only a new frame captured after stopping can authorize another turn.
        self.phase, self.detail = 'SEARCH_OBSERVE', '等待停稳后采集的新画面'
        if (self.search_at is None or frame is None
                or frame.timestamp < self.search_at + s['settle_s']):
            return STOP, False
        if not frame.boxes and now-self.search_at >= s['pause_s']:
            self.search_state, self.search_at = 'turn', None
            self.phase, self.detail = 'SEARCH_TURN', '停稳后未见车，继续搜索'
            return spin, False
        return STOP, True

    def _push_overlap(self, box, error):
        """近距离车框覆盖车头轴线时直推。退出门槛略宽，避免在边界反复切换。"""
        holding = self.phase == 'PUSH_CAR'
        aim = self.cfg['motion']['aim_x']
        min_bottom = self.cfg['arrival']['stop_bottom'] - (.05 if holding else 0)
        margin = 0 if holding else .04
        return (box[3] >= min_bottom and abs(error) <= (.22 if holding else .20)
                and box[0]+margin <= aim <= box[2]-margin)

    def _approach_wheels(self, bottom, magnitude, turn):
        m = self.cfg['motion']
        speed, sign, minimum = m['forward_speed'], m['forward_sign'], m['min_wheel_speed']
        trim = turn * m['turn_sign'] * sign
        if self.push_through and not m.get('legacy_car_speed', False):
            # 两轮分别限幅，内轮到下限时不再抬高整车的基准速度。
            left = max(minimum, min(MAX_WHEEL_SPEED, speed + trim))
            right = max(minimum, min(MAX_WHEEL_SPEED, speed - trim))
            return WheelCommand(sign * left, sign * right)

        # 独立测试和旧版比赛跟车保留原有距离减速、转弯减速和整车补偿。
        a = self.cfg['arrival']
        fraction = max(0, min(1, (bottom-a['slow_bottom'])/(a['stop_bottom']-a['slow_bottom'])))
        speed = round(speed + (m['near_speed']-speed)*fraction)
        slowdown = .6 * max(0, magnitude-m['deadband']) / (m['turn_only_error']-m['deadband'])
        trim = math.copysign(min(abs(trim), (MAX_WHEEL_SPEED-minimum)/2), trim)
        speed = max(round(speed*(1-slowdown)), minimum + abs(trim))
        left, right = speed + trim, speed - trim
        scale = max(1.0, left/MAX_WHEEL_SPEED, right/MAX_WHEEL_SPEED)
        return WheelCommand(round(sign*left/scale), round(sign*right/scale))

    def tick(self, frame, now, ready=True, *, force_pivot=False):
        if self.phase == 'ARRIVED':
            return STOP
        if frame is None or not 0 <= now-frame.timestamp <= self.cfg['vision']['max_age_s']:
            self.reset_target()
            self.key = self.last_frame_at = None
            self.search_state, self.search_at = 'pause', None
            reason = '没有有效画面' if frame is None else '画面时间异常，帧龄 {:.0f}ms'.format((now-frame.timestamp)*1000)
            self.phase, self.detail, self.command = 'WAIT_VISION', reason + '，停车', STOP
            self.previous = STOP
            return STOP
        if frame.key == self.key:
            if self.phase.startswith('SEARCH'):
                self.command, _ = self.search(now, ready)
            self.previous = self.command
            return self.command
        gap = None if self.last_frame_at is None else frame.timestamp-self.last_frame_at
        self.key, self.last_frame_at = frame.key, frame.timestamp
        if gap is not None and not 0 < gap <= self.cfg['target']['max_gap_s']:
            self.reset_target()
        boxes = frame.boxes
        if self.reference is None:
            wheels, observing = self.search(now, ready, frame)
            candidate = max(boxes, key=lambda b: (b[4], -abs(self.center(b)[0]-self.cfg['motion']['aim_x']))) if boxes else None
            if not observing:
                self.command, self.previous = wheels, wheels
                return wheels
        else:
            candidate = self.associated(boxes)
        if candidate is None:
            self.arrival_hits = 0
            if self.reference is not None:
                self.missing_since = now if self.missing_since is None else self.missing_since
                reason = '车框位置或面积变化超限' if boxes else '本帧没有有效车框'
                self.phase, self.detail, self.command = 'LOST_HOLD', reason + '，停车等待找回', STOP
                if now-self.missing_since >= self.cfg['target']['lost_timeout_s']:
                    self.reset_target()
                    self.search_state, self.search_at = 'turn', None
                    self.phase, self.detail = 'RESEARCH', '确认丢失，解除锁定，重新搜索'
            else:
                self.command = wheels
                self.detail = '新画面无目标'
            self.previous = self.command
            return self.command
        self.missing_since = None
        self.reference = candidate
        self.hits += 1
        m, a = self.cfg['motion'], self.cfg['arrival']
        error = self.center(candidate)[0]-m['aim_x']
        bottom = candidate[3]
        near = bottom >= a['stop_bottom']
        aligned = abs(error) <= a['max_error']
        # Keep translation off if the bottom of a clipped box fluctuates during a turn.
        self.near_align = (near or self.near_align) and not aligned
        self.detail = '框底 {:.1f}% / 停车线 {:.1f}% · 横偏 {:+.1f}% / 到位容差 ±{:.1f}%'.format(
            bottom*100, a['stop_bottom']*100, error*100, a['max_error']*100)
        if self.hits < self.cfg['target']['confirm_frames']:
            self.phase, self.command = 'CONFIRM', STOP
            self.detail += ' · 目标确认 {}/{}'.format(self.hits, self.cfg['target']['confirm_frames'])
        elif self.push_through and not force_pivot and self._push_overlap(candidate, error):
            self.near_align = False
            speed = m['forward_sign'] * m.get('car_push_speed', m['near_speed'])
            self.phase, self.command = 'PUSH_CAR', WheelCommand(speed, speed)
        elif near and aligned and not self.push_through:
            self.arrival_hits += 1
            self.phase = 'ARRIVED' if self.arrival_hits >= a['confirm_frames'] else 'ARRIVAL_CONFIRM'
            self.detail += ' · 到位确认 {}/{}'.format(self.arrival_hits, a['confirm_frames'])
            self.command = STOP
        else:
            self.arrival_hits = 0
            magnitude = abs(error)
            pivot = force_pivot or self.near_align or magnitude >= m['turn_only_error']
            gain = m.get('align_steer_gain', m['steer_gain']) if pivot else m['steer_gain']
            turn = 0 if magnitude <= m['deadband'] else round(math.copysign(
                min(m['turn_speed'], gain*(magnitude-m['deadband'])), error))
            if pivot:
                spin = round(math.copysign(max(m['min_wheel_speed'], abs(turn)), error)) * m['turn_sign']
                self.command = WheelCommand(spin, -spin)
                self.phase = 'NEAR_ALIGN' if self.near_align else 'ALIGN'
                if self.near_align:
                    self.detail += ' · 近距离原地对准'
            else:
                self.phase = 'APPROACH'
                self.command = self._approach_wheels(bottom, magnitude, turn)
        self.previous = self.command
        return self.command
