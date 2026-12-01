"""几何与差速运动学：只看实际发出的轮速/爪位置，不读取行为状态。

世界 X/Y 为水平面，Z 向上；车头为局部 +X，左侧为 +Y。
台阶采用轮轴接触门槛：对应支撑爪放下后轮轴才能越过 6cm 台阶。
不计算力、摩擦、打滑、惯性或真实登台能力。
"""

from copy import deepcopy
import math
from threading import RLock

from fightcar.models import SensorSnapshot
from .config import push_rotation_config, random_layout_config
from .layout import randomize_blocks, validate_seed
from .target_motion import TargetMotion, motion_config


def ray_box(origin, direction, lower, upper, limit):
    """射线与轴对齐盒的首次交点；返回距离及表面法向入射余弦。"""
    near, far, incidence = 0.0, limit, 1.0
    for o, d, low, high in zip(origin, direction, lower, upper):
        if abs(d) < 1e-10:
            if not low <= o <= high:
                return None
            continue
        first, second = sorted(((low-o)/d, (high-o)/d))
        if first > near:
            near, incidence = first, abs(d)
        far = min(far, second)
        if near > far:
            return None
    return (near, incidence) if 0 <= near <= limit else None


def rectangle_overlap(a, half_a, yaw_a, b, half_b, yaw_b):
    """两个有向矩形的 SAT 相交；边界恰好接触不算穿透。"""
    ca, sa, cb, sb = math.cos(yaw_a), math.sin(yaw_a), math.cos(yaw_b), math.sin(yaw_b)
    dx, dy = b[0]-a[0], b[1]-a[1]
    for ax, ay in ((ca,sa),(-sa,ca),(cb,sb),(-sb,cb)):
        ra = half_a[0]*abs(ca*ax+sa*ay) + half_a[1]*abs(-sa*ax+ca*ay)
        rb = half_b[0]*abs(cb*ax+sb*ay) + half_b[1]*abs(-sb*ax+cb*ay)
        if abs(dx*ax+dy*ay) >= ra+rb:
            return False
    return True


def clip_bumper_span(points, half_width):
    """裁剪至保险杠左右范围，避免把未接触的角当作施力点。"""
    for sign in (-1, 1):
        clipped = []
        if not points:
            break
        previous = points[-1]
        for current in points:
            inside = sign*current[1] <= half_width
            before = sign*previous[1] <= half_width
            if inside != before:
                t = (sign*half_width-previous[1])/(current[1]-previous[1])
                clipped.append((previous[0]+t*(current[0]-previous[0]), sign*half_width))
            if inside:
                clipped.append(current)
            previous = current
        points = clipped
    return points


class World:
    def __init__(self, config, robot, scenario='mission', *, randomize=None, seed=None):
        self.cfg, self.robot, self.lock = config, robot, RLock()
        self.push_rotation = push_rotation_config(config)
        self.scenario = deepcopy(config['scenarios'][scenario])
        self.x, self.y, heading = self.scenario['start']
        self.yaw = math.radians(heading)
        self.now = 0.0
        self.raw_speeds = {robot['drive']['left_id']: 0, robot['drive']['right_id']: 0}
        self.servos = dict(zip(robot['support']['ids'], robot['support']['poses']['stowed']))
        self.wheel_angles = [0.0, 0.0]
        self.blocks = [] if self.scenario.get('hide_blocks') else deepcopy(config['blocks'])
        if 'block_ids' in self.scenario:
            self.blocks = [b for b in self.blocks if b['id'] in self.scenario['block_ids']]
        if self.scenario.get('target_xy_m'):
            self.blocks[0]['xy_m'] = self.scenario['target_xy_m']
        if self.blocks and 'target_yaw_deg' in self.scenario:
            self.blocks[0]['yaw_deg'] = self.scenario['target_yaw_deg']
        options = random_layout_config(config)
        validate_seed(seed)
        if randomize is not None and type(randomize) is not bool:
            raise ValueError('随机摆放开关必须为 true 或 false')
        if randomize is False and seed is not None:
            raise ValueError('固定布局不能同时指定随机布局编号')
        requested = (options['enabled'] or seed is not None) if randomize is None else randomize
        self.randomized = bool(requested and self.scenario.get('randomize_blocks', True) and self.blocks)
        self.layout_seed = None
        if self.randomized:
            self.blocks, self.layout_seed = randomize_blocks(
                self.blocks, config, self.scenario['start'], options, seed)
        movement = motion_config(config, self.scenario)
        self.target_motion = TargetMotion(movement) if movement else None
        if movement:
            next(b for b in self.blocks if b['id'] == movement['block_id'])['xy_m'] = list(movement['waypoints_m'][0])
        for b in self.blocks:
            b['yaw_deg'] = b.get('yaw_deg', 0.0)
            b.update(dropped=False, dropped_at=None, pushed_distance_m=0.0,
                     initial_yaw_deg=b['yaw_deg'], rotation_travel_deg=0.0,
                     base_m=self.floor_height(*b['xy_m']))
        self.initial_block_poses = [dict(id=b['id'], xy_m=list(b['xy_m']), yaw_deg=b['yaw_deg'])
                                    for b in self.blocks]
        self.ever_on = self.all_wheels_on()
        self.fell = False
        self.blocked = ''
        self.path = [(self.x, self.y, self.base_height())]
        self.samples = 0

    @property
    def v(self):
        return self.cfg['vehicle']

    def point(self, forward, left, x=None, y=None, yaw=None):
        x = self.x if x is None else x
        y = self.y if y is None else y
        yaw = self.yaw if yaw is None else yaw
        return (x + math.cos(yaw)*forward - math.sin(yaw)*left,
                y + math.sin(yaw)*forward + math.cos(yaw)*left)

    def on_stage(self, x, y):
        half = self.cfg['arena']['platform_size_m']/2
        return abs(x) < half and abs(y) < half

    def floor_height(self, x, y):
        return self.cfg['arena']['platform_height_m'] if self.on_stage(x, y) else 0.0

    def axle_points(self, index, x=None, y=None, yaw=None):
        forward = self.v['wheelbase_m']/2 * (1 if index == 0 else -1)
        return [self.point(forward, side*self.v['track_m']/2, x, y, yaw) for side in (1, -1)]

    def all_wheels_on(self):
        return all(self.on_stage(*p) for i in (0, 1) for p in self.axle_points(i))

    def axle_height(self, index):
        return sum(self.floor_height(*p) for p in self.axle_points(index))/2

    def base_height(self):
        return (self.axle_height(0) + self.axle_height(1))/2

    def pitch(self):
        return math.atan2(self.axle_height(0)-self.axle_height(1), self.v['wheelbase_m'])

    def claw_deployed(self, axle):
        ids = self.robot['support']['ids']
        pose = self.robot['support']['poses']['front' if axle == 0 else 'rear']
        indices = (0, 1) if axle == 0 else (2, 3)
        return all(abs(self.servos[ids[i]] - pose[i]) <= 3 for i in indices)

    def wheel_speeds(self):
        d = self.robot['drive']
        return (self.raw_speeds[d['left_id']] * self.v['left_polarity'],
                self.raw_speeds[d['right_id']] * self.v['right_polarity'])

    def advance(self, dt):
        with self.lock:
            target_time = self.now + dt
            # 小步长保证高速/加速仿真时也不会跨过台阶门槛。
            remaining = dt
            while remaining > 1e-10:
                step = min(.01, remaining)
                self._move(step)
                self._move_target(step)
                self.now += step
                remaining -= step
            self.now = target_time  # 消除浮点舍入导致的极小剩余发送间隔。
            if not self.path or math.hypot(self.x-self.path[-1][0], self.y-self.path[-1][1]) > .015:
                self.path.append((self.x, self.y, self.base_height()+.004))
                if len(self.path) > 2000:
                    self.path = self.path[::2]

    def _move_target(self, dt):
        motion = self.target_motion
        if motion is None or motion.paused:
            return
        block = next(b for b in self.blocks if b['id'] == motion.options['block_id'])
        if block['dropped']:
            motion.blocked = True
            return
        desired = motion.proposed_position(block['xy_m'], dt)
        limit = self.target_limit()
        position = [max(-limit, min(limit, value)) for value in desired]
        boundary = position != desired
        candidate = dict(block, xy_m=position)
        # 外部移动的目标也不能穿过小车或其他方块；被挡住时暂停路径进度。
        collision = (self._overlaps_car(candidate, self.x, self.y, self.yaw)
                     or any(other is not block and self._blocks_overlap(candidate, *position, other)
                            for other in self.blocks))
        motion.blocked = collision or boundary
        motion.block_reason = '小车或其他方块' if collision else '台面边界' if boundary else ''
        if not collision:
            motion.travel_m += math.hypot(position[0]-block['xy_m'][0], position[1]-block['xy_m'][1])
            block['xy_m'] = position
            motion.applied(position, dt)

    def target_limit(self):
        block = next(b for b in self.blocks if b['id'] == self.target_motion.options['block_id'])
        return self.cfg['arena']['platform_size_m']/2 - block['size_m']/math.sqrt(2) - 1e-6

    def _move(self, dt):
        left, right = [u*self.v['speed_scale_m_s'] for u in self.wheel_speeds()]
        speed, omega = (left+right)/2, (right-left)/self.v['track_m']
        yaw = self.yaw + omega*dt
        if abs(omega) > 1e-10:
            x = self.x + speed/omega*(math.sin(yaw)-math.sin(self.yaw))
            y = self.y - speed/omega*(math.cos(yaw)-math.cos(self.yaw))
        else:
            x, y = self.point(speed*dt, 0)
        self.blocked = ''
        outer = self.cfg['arena']['outer_size_m']/2
        corners = [self.point(f*self.v['length_m']/2, s*self.v['width_m']/2, x, y, yaw)
                   for f in (-1, 1) for s in (-1, 1)]
        if any(abs(px) >= outer or abs(py) >= outer for px, py in corners):
            self.blocked = '外围栏'
        for axle in (0, 1):
            old = self.axle_points(axle)
            new = self.axle_points(axle, x, y, yaw)
            rising = any(not self.on_stage(*a) and self.on_stage(*b) for a, b in zip(old, new))
            if rising and not self.claw_deployed(axle):
                self.blocked = ('前' if axle == 0 else '后') + '轮轴等待支撑爪'
        # 前保险杠接触才推动；偏心接触产生简化转动，不计算力或摩擦。
        changes = []
        car_bottom = self.base_height() + self.v['wheel_radius_m']
        car_top = self.base_height() + self.v['height_m']
        for b in self.blocks:
            # 下落后仍可能与车头接触；按高度和有向矩形求交，不能直接移除碰撞。
            if (b['base_m'] + b['size_m'] <= car_bottom or b['base_m'] >= car_top
                    or not self._overlaps_car(b, x, y, yaw)):
                continue
            if self.target_motion and b['id'] == self.target_motion.options['block_id']:
                self.blocked = '接触移动目标'
                break
            bx, by = b['xy_m']
            forward = (bx-x)*math.cos(yaw)+(by-y)*math.sin(yaw)
            if speed <= 0 or forward < self.v['length_m']/2 or not self.all_wheels_on():
                self.blocked = '方块侧面/后方接触'
                break
            contact = self._front_contact(b, x, y, yaw)
            if contact is None:
                self.blocked = '方块侧面/后方接触'
                break
            near, lever = contact
            shift = max(0.0, self.v['length_m']/2 - near + 1e-7)
            # 限于本步真实推进量，初始位置重叠的修正不能产生瞬时大转角。
            travel = min(shift, max(0.0, speed*dt) + abs(omega*dt)*self.v['width_m']/2)
            turn = self._contact_turn(b, yaw, lever, travel)
            nx, ny = bx + shift*math.cos(yaw), by + shift*math.sin(yaw)
            candidate = dict(b, xy_m=[nx, ny], yaw_deg=b['yaw_deg']+math.degrees(turn))
            # 转动可能再次侵入车头；只向前消除穿透，不向后拉回方块。
            after = self._front_contact(candidate, x, y, yaw)
            extra = max(0.0, self.v['length_m']/2 - after[0] + 1e-7) if after else 0.0
            nx, ny = nx+extra*math.cos(yaw), ny+extra*math.sin(yaw)
            candidate['xy_m'] = [nx, ny]
            block_yaw = math.radians(candidate['yaw_deg'])
            world_extent = b['size_m']/2*(abs(math.cos(block_yaw))+abs(math.sin(block_yaw)))
            if (max(abs(nx), abs(ny)) + world_extent >= outer
                    or any(other is not b and self._blocks_overlap(candidate, nx, ny, other)
                           for other in self.blocks)):
                self.blocked = '方块被围栏/其他方块挡住'
                break
            changes.append((b, nx, ny, shift+extra, candidate['yaw_deg'], turn))
        if not self.blocked:
            self.x, self.y, self.yaw = x, y, math.atan2(math.sin(yaw), math.cos(yaw))
            for b, nx, ny, shift, angle, turn in changes:
                b['xy_m'] = [nx, ny]
                b['yaw_deg'] = angle
                b['rotation_travel_deg'] += abs(math.degrees(turn))
                b['pushed_distance_m'] += shift
                # 几何掉落规则：块中心越出台面，落至下层；不可直接反馈给行为。
                if b['base_m'] > 0 and not self.on_stage(nx, ny):
                    b.update(dropped=True, dropped_at=self.now+dt, base_m=0.0)
        for i, velocity in enumerate((left, right)):
            self.wheel_angles[i] += velocity*dt/self.v['wheel_radius_m']
        on = self.all_wheels_on()
        if self.ever_on and not on:
            self.fell = True
        self.ever_on |= on

    def _front_contact(self, block, x, y, yaw):
        """保险杠实际覆盖的最近点/线段，以及相对块中心的横向偏心距。"""
        dx, dy = block['xy_m'][0]-x, block['xy_m'][1]-y
        forward = dx*math.cos(yaw)+dy*math.sin(yaw)
        left = -dx*math.sin(yaw)+dy*math.cos(yaw)
        relative = math.radians(block['yaw_deg'])-yaw
        c, s, half = math.cos(relative), math.sin(relative), block['size_m']/2
        points = [(forward+half*(f*c-side*s), left+half*(f*s+side*c))
                  for f, side in ((-1,-1), (1,-1), (1,1), (-1,1))]
        points = clip_bumper_span(points, self.v['width_m']/2)
        if not points:
            return None
        near = min(p[0] for p in points)
        touching = [p[1] for p in points if p[0]-near < 1e-9]
        return near, (min(touching)+max(touching))/2-left

    def _contact_turn(self, block, car_yaw, lever, travel):
        """几何转动近似：Δθ=-gain×偏心距×推进量/(边长²/2)，按行程限幅。"""
        cfg = self.push_rotation
        if not cfg['enabled'] or abs(lever) < 1e-9 or travel <= 0:
            return 0.0
        turn = -cfg['gain']*lever*travel/(block['size_m']**2/2)
        limit = math.radians(cfg['max_turn_deg_per_m'])*travel
        turn = max(-limit, min(limit, turn))
        # 到面与保险杠平行时截断过冲，避免接触角在面两侧来回跳动。
        relative = (math.radians(block['yaw_deg'])-car_yaw+math.pi/4) % (math.pi/2)-math.pi/4
        if relative*turn < 0 and abs(turn) > abs(relative):
            turn = -relative
        return turn

    def _overlaps_car(self, block, x, y, yaw):
        return rectangle_overlap((x,y), (self.v['length_m']/2,self.v['width_m']/2), yaw,
                                 block['xy_m'], (block['size_m']/2,)*2, math.radians(block['yaw_deg']))

    @staticmethod
    def _blocks_overlap(block, x, y, other):
        return rectangle_overlap((x,y), (block['size_m']/2,)*2, math.radians(block['yaw_deg']),
                                 other['xy_m'], (other['size_m']/2,)*2, math.radians(other['yaw_deg']))

    def arena_boxes(self):
        """仅场地固定轴对齐盒；方块的射线与碰撞另按实际角度求交。"""
        a = self.cfg['arena']
        half, outer, h = a['platform_size_m']/2, a['outer_size_m']/2, a['fence_height_m']
        result = [((-half, -half, -.01), (half, half, a['platform_height_m']), 'platform')]
        result.extend([((-outer-.04, -outer, 0), (-outer, outer, h), 'fence'),
                       ((outer, -outer, 0), (outer+.04, outer, h), 'fence'),
                       ((-outer, -outer-.04, 0), (outer, -outer, h), 'fence'),
                       ((-outer, outer, 0), (outer, outer+.04, h), 'fence')])
        return result

    def cast(self, origin, direction, limit, ignore=None):
        hits = []
        for lower, upper, name in self.arena_boxes():
            if name == ignore:
                continue
            hit = ray_box(origin, direction, lower, upper, limit)
            if hit is not None:
                hits.append((hit[0], hit[1], name))
        for b in self.blocks:
            if b['id'] == ignore:
                continue
            yaw = math.radians(b['yaw_deg']); c, s = math.cos(yaw), math.sin(yaw)
            dx, dy = origin[0]-b['xy_m'][0], origin[1]-b['xy_m'][1]
            local_origin = (c*dx+s*dy, -s*dx+c*dy, origin[2])
            local_direction = (c*direction[0]+s*direction[1], -s*direction[0]+c*direction[1], direction[2])
            half, z = b['size_m']/2, b['base_m']
            hit = ray_box(local_origin, local_direction, (-half,-half,z), (half,half,z+2*half), limit)
            if hit is not None:
                hits.append((hit[0], hit[1], b['id']))
        return min(hits) if hits else None

    def sensor_points(self):
        s = self.cfg['sensors']
        return [self.point(f*s['edge_forward_m'], side*s['edge_side_m'])
                for f, side in ((1, 1), (1, -1), (-1, -1), (-1, 1))]

    def snapshot(self):
        with self.lock:
            cfg, s = self.robot['sensors'], self.cfg['sensors']
            adc, io = [0]*10, [1-cfg['photo_active_level']]*8
            base = self.base_height()
            for i, angle in enumerate((0, -math.pi/2, math.pi, math.pi/2)):
                heading = self.yaw+angle
                direction = (math.cos(heading), math.sin(heading), 0)
                offset = self.v['length_m']/2 if i%2 == 0 else self.v['width_m']/2
                origin = (self.x+direction[0]*offset, self.y+direction[1]*offset, base+.025)
                low = self.cast(origin, direction, s['photo_range_m'])
                io[cfg['photo_channels'][i]] = cfg['photo_active_level'] if low else 1-cfg['photo_active_level']
                high = self.cast((origin[0], origin[1], base+.11), direction, s['distance_range_m'])
                value = 0 if high is None else s['distance_adc_gain']/(high[0]+.05)*high[1]**s['distance_incidence_power']
                adc[cfg['distance_channels'][i]] = max(0, min(4095, round(value)))
            for ch, sign in zip(cfg['gray_channels'], (1, -1)):
                p = self.point(sign*s['gray_offset_m'], 0)
                adc[ch] = s['gray_stage_adc'] if self.on_stage(*p) else s['gray_floor_adc']
            edge = cfg['edge_photo']
            for ch, p in zip(edge['channels'], self.sensor_points()):
                io[ch] = 1-edge['active_level'] if self.on_stage(*p) else edge['active_level']
            self.samples += 1
            return SensorSnapshot(self.now, tuple(adc), tuple(io))

    def camera_pose(self):
        c = self.cfg['camera']
        x, y = self.point(c['forward_m'], 0)
        return (x, y, self.base_height()+c['height_m']), self.yaw

    def camera_position(self, block):
        eye, yaw = self.camera_pose()
        x, y = block['xy_m']; z = block['base_m']+block['size_m']/2
        dx, dy = x-eye[0], y-eye[1]
        forward, down = dx*math.cos(yaw)+dy*math.sin(yaw), eye[2]-z
        pitch = math.radians(self.cfg['camera'].get('pitch_deg', 0))
        return (dx*math.sin(yaw)-dy*math.cos(yaw), down*math.cos(pitch)-forward*math.sin(pitch),
                forward*math.cos(pitch)+down*math.sin(pitch))

    def view(self):
        with self.lock:
            motion = self.target_motion
            return dict(x=self.x, y=self.y, yaw=self.yaw, base=self.base_height(), pitch=self.pitch(),
                        time=self.now, wheels=self.wheel_speeds(), wheel_angles=tuple(self.wheel_angles),
                        claws=(self.claw_deployed(0), self.claw_deployed(1)),
                        blocked=self.blocked, fell=self.fell, path=list(self.path),
                        blocks=deepcopy(self.blocks),
                        target_goal=list(motion.goal) if motion and motion.mode == 'manual' and motion.goal else None,
                        sensor_points=self.sensor_points(), camera=self.camera_pose())
