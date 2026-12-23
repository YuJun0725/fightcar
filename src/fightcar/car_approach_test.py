"""独立敌车搜索/靠近试验；默认模拟，--observe只读，--hardware才驱动。"""
import argparse
import http.client
import json
import math
from pathlib import Path
import signal
import threading
import time

from fightcar.behaviors.approach_car import CarApproach, CarFrame, STOP


def load_config(path, speed=None, steer_gain=None, *, max_forward_speed=512):
    cfg = json.loads(path.read_text(encoding='utf-8-sig'))
    motion = cfg['motion']
    # 旧配置共用一个增益，命令行覆盖前保留原地对准的设置。
    motion.setdefault('align_steer_gain', motion['steer_gain'])
    if steer_gain is not None:
        if type(steer_gain) not in (int, float) or not 1 <= steer_gain <= 4000:
            raise ValueError('--steer-gain 须在 1～4000 之间')
        motion['steer_gain'] = steer_gain
    if speed is not None:
        if type(speed) is not int or not 350 <= speed <= max_forward_speed:
            raise ValueError(f'--speed 须为 350～{max_forward_speed} 的整数')
        if speed < cfg['motion']['near_speed']:
            raise ValueError('--speed 不能低于配置中的近距离速度')
        cfg['motion']['forward_speed'] = speed
    cfg['arrival'].setdefault('max_error', .08)
    bounds = {
        'vision': {'port': (1, 65535), 'poll_s': (.01, 1), 'timeout_s': (.01, 2), 'max_age_s': (.05, 2)},
        'target': {'confidence': (.01, 1), 'min_area_fraction': (0, .5), 'confirm_frames': (2, 20),
                   'max_gap_s': (.05, 2), 'association_x': (.01, .5), 'association_y': (.01, .5),
                   'max_area_ratio': (1, 10), 'lost_timeout_s': (.05, 5)},
        'motion': {'forward_speed': (350, max_forward_speed), 'near_speed': (350, 512), 'turn_speed': (350, 512), 'min_wheel_speed': (350, 512),
                   'steer_gain': (1, 4000), 'align_steer_gain': (1, 4000), 'deadband': (0, .4), 'turn_only_error': (.01, .5), 'aim_x': (.1, .9)},
        'search': {'speed': (350, 512), 'turn_s': (.05, 2), 'pause_s': (.1, 3), 'settle_s': (.01, 1)},
        'arrival': {'slow_bottom': (.05, .95), 'stop_bottom': (.1, .98),
                    'max_error': (.01, .25), 'confirm_frames': (2, 20)},
        'drive': {'left_id': (1, 253), 'right_id': (1, 253), 'refresh_s': (.05, 1)},
        'runtime': {'period_s': (.01, .05), 'timeout_s': (1, 600), 'log_s': (.1, 5)},
    }
    integers = {'port', 'confirm_frames', 'forward_speed', 'near_speed', 'turn_speed', 'min_wheel_speed', 'speed', 'left_id', 'right_id'}
    for group, fields in bounds.items():
        for key, (low, high) in fields.items():
            v = cfg[group][key]
            if type(v) not in (int, float) or not math.isfinite(v) or not low <= v <= high or (key in integers and type(v) is not int):
                raise ValueError('参数无效：{}.{}'.format(group, key))
    for group, key in [('motion', 'forward_sign'), ('motion', 'turn_sign'), ('search', 'direction')]:
        if type(cfg[group][key]) is not int or cfg[group][key] not in (-1, 1):
            raise ValueError('方向参数须为±1')
    if (not cfg['arrival']['slow_bottom'] < cfg['arrival']['stop_bottom'] or
            not cfg['motion']['deadband'] < cfg['motion']['turn_only_error'] or
            cfg['motion']['near_speed'] > cfg['motion']['forward_speed'] or
            cfg['search']['settle_s'] >= cfg['search']['pause_s'] or
            cfg['search']['mode'] not in ('step', 'continuous') or
            cfg['drive']['left_id'] == cfg['drive']['right_id'] or
            min(cfg['motion']['near_speed'], cfg['motion']['turn_speed'], cfg['search']['speed']) < cfg['motion']['min_wheel_speed']):
        raise ValueError('速度/阈值/搜索时序/驱动ID组合无效')
    if (type(cfg['drive']['reverse']) is not bool
            or type(cfg['target']['class_id']) is not int or cfg['target']['class_id'] < 0):
        raise ValueError('驱动/类别参数无效')
    return cfg


def parse_frame(record, cfg, received_at):
    if record.get('ok') is not True:
        return None
    age, stamp, sequence = record['age_s'], record['timestamp_s'], record['sequence']
    width, height = record['image_size']
    if (any(type(v) not in (int, float) or not math.isfinite(v) for v in (age, stamp, width, height))
            or age < 0 or age > cfg['vision']['max_age_s'] or min(width, height) <= 0
            or type(sequence) is not int or sequence < 0):
        raise ValueError('检测帧时间或画幅无效')
    boxes = []
    for target in record['targets']:
        if target['class_id'] != cfg['target']['class_id']:
            continue
        score = target['confidence']
        x1, y1, x2, y2 = target['bbox_xyxy']
        if any(type(v) not in (int, float) or not math.isfinite(v) for v in (score, x1, y1, x2, y2)):
            raise ValueError('检测框含无效数值')
        if not 0 <= score <= 1 or not (0 <= x1 < x2 <= width and 0 <= y1 < y2 <= height):
            raise ValueError('检测框越界')
        if (score >= cfg['target']['confidence']
                and (x2-x1)*(y2-y1)/(width*height) >= cfg['target']['min_area_fraction']):
            boxes.append((x1/width, y1/height, x2/width, y2/height, score))
    # Use reported age plus request latency; do not compare clocks across hosts.
    return CarFrame((sequence, stamp), received_at-age, tuple(boxes))


class DetectionReader:
    def __init__(self, cfg):
        self.cfg = cfg
        self.frame = None
        self.error = '尚未收到检测数据'
        self.stopping = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True)

    def run(self):
        key = None
        while not self.stopping.is_set():
            v = self.cfg['vision']
            client = http.client.HTTPConnection(v['host'], v['port'], timeout=v['timeout_s'])
            try:
                started = time.monotonic()
                client.request('GET', '/api/detections')
                response = client.getresponse()
                raw = response.read(1048577)
                if response.status != 200 or len(raw) > 1048576:
                    raise ValueError('视觉HTTP状态或响应长度异常')
                frame = parse_frame(json.loads(raw), self.cfg, started)
                if frame is None:
                    self.frame = None
                    self.error = '相机服务没有有效新画面'
                elif frame.key != key:
                    key, self.frame, self.error = frame.key, frame, None
                # Repeated sequence never refreshes timestamp or confirmation count.
            except (OSError, ValueError, TypeError, KeyError, http.client.HTTPException) as error:
                self.frame, self.error = None, str(error)
            finally:
                client.close()
            self.stopping.wait(v['poll_s'])

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *unused):
        self.stopping.set()
        self.thread.join(self.cfg['vision']['timeout_s']+.2)


def stop_and_drain(apply):
    deadline = time.monotonic()+2.0
    while not apply(STOP):
        if time.monotonic() >= deadline:
            raise TimeoutError('停车指令未能在时限内发完')
        time.sleep(.02)


def run_trial(cfg, latest, apply, vision_error=lambda: ''):
    control = CarApproach(cfg)
    started = last_log = time.monotonic()
    phase = None
    ready = True
    try:
        while time.monotonic()-started < cfg['runtime']['timeout_s']:
            cycle = time.monotonic()
            frame = latest()
            wheels = control.tick(frame, cycle, ready)
            ready = apply(wheels)
            if control.phase != phase or cycle-last_log >= cfg['runtime']['log_s']:
                detail = control.detail
                if control.phase == 'WAIT_VISION' and vision_error():
                    detail += ' · '+vision_error()
                print('{} · {} · 左右轮建议 ({}, {})'.format(control.phase, detail, wheels.left, wheels.right), flush=True)
                phase, last_log = control.phase, cycle
            if control.phase == 'ARRIVED':
                return True, '车框已达到停车线，横偏在允许范围内，停车结束'
            time.sleep(max(0, cfg['runtime']['period_s']-(time.monotonic()-cycle)))
        return False, '测试总时限到，停车结束'
    finally:
        stop_and_drain(apply)


def hardware(cfg, reader):
    from uptech import UpTech
    from fightcar.control.drive import drive_output
    up = UpTech()
    with drive_output(up, cfg) as apply:
        return run_trial(cfg, lambda: reader.frame, apply, lambda: reader.error or '')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=Path('config/car_approach_test.json'))
    parser.add_argument('--speed', type=int, help='直行靠近基准控制值 350～512，仅本次生效，不改搜索和转向参数')
    parser.add_argument('--steer-gain', type=float, help='行进纠偏增益 1～4000，越小转弯越缓，不影响原地对准')
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--hardware', action='store_true', help='真实轮控；本独立测试不读取光电或灰度')
    modes.add_argument('--observe', action='store_true', help='读取真实识别服务，只打印建议轮速，不打开硬件')
    args = parser.parse_args()
    try:
        cfg = load_config(args.config, args.speed, args.steer_gain)
    except ValueError as error:
        parser.error(str(error))
    motion = cfg['motion']
    print(f"直行基准 {motion['forward_speed']} · 行进纠偏增益 {motion['steer_gain']:g} · 近距 {motion['near_speed']} · 搜索 {cfg['search']['speed']} · 转向上限 {motion['turn_speed']}", flush=True)
    if args.hardware:
        print('独立跟车无防掉台保护，请仅在平地使用。', flush=True)

    def interrupted(*unused):
        raise KeyboardInterrupt
    for signum in (signal.SIGTERM, getattr(signal, 'SIGHUP', signal.SIGTERM)):
        signal.signal(signum, interrupted)
    try:
        if args.hardware or args.observe:
            with DetectionReader(cfg) as reader:
                result = hardware(cfg, reader) if args.hardware else run_trial(
                    cfg, lambda: reader.frame, lambda wheels: True, vision_error=lambda: reader.error or '')
        else:
            print('模拟输入；未连接相机、网络或电机。', flush=True)
            started = time.monotonic()
            def latest():
                now = time.monotonic()
                elapsed = now-started
                bottom = min(.9, .3+elapsed*.15)
                x = .67 if elapsed < 1.5 else .5
                number = int(elapsed/.05)
                return CarFrame((number, 0), started+number*.05, () if elapsed < .2 else ((x-.1,bottom-.2,x+.1,bottom,.9),))
            result = run_trial(cfg, latest, lambda wheels: True)
        print(result[1], flush=True)
        return 0 if result[0] else 1
    except KeyboardInterrupt:
        print('人工中断，已执行退出停车')
        return 130
    except (OSError, RuntimeError, ValueError, KeyError, TypeError) as error:
        print('测试结束：{}'.format(error), flush=True)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
