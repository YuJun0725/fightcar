"""仅在场景初始化时生成方块布局；局部随机源可按编号复现。"""

from copy import deepcopy
import math
import random


def validate_seed(seed):
    if seed is not None and (type(seed) is not int or not 0 <= seed < 2**32):
        raise ValueError('布局编号必须为 0～4294967295 的整数')


def randomize_blocks(blocks, config, start, options, seed=None):
    validate_seed(seed)
    seed = random.SystemRandom().getrandbits(32) if seed is None else seed
    rng = random.Random(seed)  # 不改变其他模块或其他场景的随机序列。
    placed = []
    half_stage = config['arena']['platform_size_m']/2
    vehicle = config['vehicle']
    car_radius = math.hypot(vehicle['length_m']/2+vehicle['claw_reach_m'], vehicle['width_m']/2)
    for original in blocks:
        block = deepcopy(original)
        half = block['size_m']/2
        if not math.isfinite(half) or half <= 0:
            raise ValueError('随机布局的方块边长必须大于零且有限')
        radius = half*math.sqrt(2)
        for _ in range(options['max_attempts']):
            angle = rng.uniform(-180, 180) if options['random_yaw'] else block.get('yaw_deg', 0.)
            radians = math.radians(angle)
            extent = half*(abs(math.cos(radians))+abs(math.sin(radians)))
            limit = half_stage-options['edge_clearance_m']-extent
            if limit <= 0:
                continue
            x, y = rng.uniform(-limit, limit), rng.uniform(-limit, limit)
            # 外接圆留距：含方块四角、完整车体及伸出的支撑爪。
            if math.hypot(x-start[0], y-start[1]) < car_radius+radius+options['car_clearance_m']:
                continue
            if any(math.hypot(x-b['xy_m'][0], y-b['xy_m'][1]) <
                   radius+b['size_m']/math.sqrt(2)+options['block_clearance_m'] for b in placed):
                continue
            block.update(xy_m=[x, y], yaw_deg=angle)
            placed.append(block)
            break
        else:
            raise ValueError('无法随机摆放方块 {}：请减小间距/方块数量或扩大台面（布局编号 {}）'.format(
                block['id'], seed))
    return placed, seed
