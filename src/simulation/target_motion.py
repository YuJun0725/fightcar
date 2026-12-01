"""自动路径或手动指令移动测试方块；不读取小车行为，只供场景使用。"""

import math


def motion_config(config, scenario):
    options = scenario.get('target_motion')
    if options is None:
        return None
    required = {'block_id', 'waypoints_m', 'speed_m_s', 'dwell_s'}
    if not isinstance(options, dict) or not required <= set(options) <= required | {'mode', 'manual_speed_m_s'}:
        raise ValueError('target_motion 需要 block_id/waypoints_m/speed_m_s/dwell_s')
    if options.get('mode', 'auto') not in ('auto', 'manual'):
        raise ValueError('target_motion.mode 必须为 auto/manual')
    manual_speed = options.get('manual_speed_m_s', .08)
    if type(manual_speed) not in (int, float) or not math.isfinite(manual_speed) or not .01 <= manual_speed <= .20:
        raise ValueError('手动目标速度须在0.01～0.20m/s之间')
    blocks = {b['id']: b for b in config['blocks']}
    identity = options['block_id']
    if (not isinstance(identity, str) or identity not in blocks or scenario.get('hide_blocks')
            or identity not in scenario.get('block_ids', blocks)):
        raise ValueError('移动目标必须是场景中可见的方块')
    if scenario.get('randomize_blocks', True):
        raise ValueError('移动目标专项场景须设置 randomize_blocks=false')
    for key in ('speed_m_s', 'dwell_s'):
        value = options[key]
        if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
            raise ValueError('target_motion.' + key + ' 必须为非负有限数值')
    if options['speed_m_s'] <= 0:
        raise ValueError('移动目标速度须大于零')
    points = options['waypoints_m']
    if not isinstance(points, list) or len(points) < 2:
        raise ValueError('移动目标至少需要两个路径点')
    limit = config['arena']['platform_size_m']/2 - blocks[identity]['size_m']/math.sqrt(2)
    for point in points:
        if (not isinstance(point, list) or len(point) != 2
                or any(type(v) not in (int, float) or not math.isfinite(v) or abs(v) >= limit for v in point)):
            raise ValueError('移动路径点须为台面内留出方块尺寸的 [x米,y米]')
    if all(point == points[0] for point in points):
        raise ValueError('移动目标的路径点不能全部相同')
    return dict(options)


class TargetMotion:
    def __init__(self, options):
        self.options = options
        self.elapsed = 0.0
        self.paused = False
        self.blocked = False
        self.block_reason = ''
        self.travel_m = 0.0
        self.mode = options.get('mode', 'auto')
        self.manual_speed = options.get('manual_speed_m_s', .08)
        self.direction, self.goal = (0.0, 0.0), None
        self.rejoining = False
        points = options['waypoints_m']
        self.segments = []
        for a, b in zip(points, points[1:] + points[:1]):
            if options['dwell_s']:
                self.segments.append((options['dwell_s'], a, a))
            duration = math.hypot(b[0]-a[0], b[1]-a[1]) / options['speed_m_s']
            if duration:
                self.segments.append((duration, a, b))
        self.period = sum(s[0] for s in self.segments)

    def clear_input(self):
        self.direction, self.goal = (0.0, 0.0), None

    def set_mode(self, mode):
        if mode not in ('auto', 'manual'):
            raise ValueError('目标移动模式必须为auto/manual')
        if mode != self.mode:
            self.mode, self.paused = mode, False
            self.rejoining = mode == 'auto'
            self.clear_input()

    @staticmethod
    def toward(current, goal, distance):
        dx, dy = goal[0]-current[0], goal[1]-current[1]
        length = math.hypot(dx, dy)
        scale = min(1.0, distance/length) if length else 0.0
        return [current[0]+dx*scale, current[1]+dy*scale]

    def proposed_position(self, current, dt):
        if self.mode == 'auto':
            if self.rejoining:
                return self.toward(current, self.position(self.elapsed), self.options['speed_m_s']*dt)
            return self.position(self.elapsed + dt)
        if self.goal is not None:
            return self.toward(current, self.goal, self.manual_speed*dt)
        return [current[i]+self.direction[i]*self.manual_speed*dt for i in (0, 1)]

    def applied(self, position, dt):
        if self.mode == 'auto':
            if self.rejoining:
                self.rejoining = math.hypot(*(position[i]-self.position(self.elapsed)[i] for i in (0, 1))) > 1e-8
            else:
                self.elapsed += dt
        elif self.goal is not None and math.hypot(*(position[i]-self.goal[i] for i in (0, 1))) < 1e-8:
            self.goal = None

    def position(self, elapsed):
        remaining = elapsed % self.period
        for duration, a, b in self.segments:
            if remaining <= duration:
                ratio = remaining / duration
                return [a[i] + (b[i]-a[i])*ratio for i in (0, 1)]
            remaining -= duration
        return list(self.segments[0][1])
