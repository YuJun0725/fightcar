"""批量复测斜角登台，只用虚拟硬件；独立记录真值供核对，不传给比赛程序。"""

import argparse
from copy import deepcopy
import json
import logging
import math
from pathlib import Path

from .config import load
from .session import Session


def run_case(cfg, robot, angle, *, rear=False, offset=0.0, side=0, speed=100):
    config = deepcopy(cfg)
    rotation = math.radians(side)
    x, y = -1.58, offset
    start = [x*math.cos(rotation)-y*math.sin(rotation),
             x*math.sin(rotation)+y*math.cos(rotation), side+(180 if rear else 0)+angle]
    config['scenarios']['climb-check'] = dict(task='climb', start=start, hide_blocks=True,
                                             randomize_blocks=False)
    session = Session(config, robot, 'climb-check')
    session.set_drive_speed(speed)
    session.run()
    prepared = next((p for p in session.state_poses if p['state'] == 'prepare'), None)
    error = None if prepared is None else abs((prepared['heading_deg']-side+90)%180-90)
    stamps = session.hardware.sample_times
    return dict(angle_deg=angle, rear=rear, offset_m=offset, side_deg=side, speed_percent=speed,
                result=session.result, all_wheels_on=session.world.all_wheels_on(),
                alignment_error_deg=error, fell=session.world.fell,
                final_wheels=session.world.wheel_speeds(), simulation_time_s=session.world.now,
                max_sample_gap_s=max((b-a for a,b in zip(stamps,stamps[1:])), default=0),
                state_poses=session.state_poses, messages=list(session.messages))


def report(rows):
    passed = lambda r: (r['result'] == 0 and r['all_wheels_on'] and not r['fell']
                       and not any(r['final_wheels']) and r['alignment_error_deg'] is not None
                       and r['alignment_error_deg'] <= 8)
    return dict(cases=len(rows), passed=sum(passed(r) for r in rows),
                completed=sum(r['result'] == 0 and r['all_wheels_on'] for r in rows),
                max_alignment_error_deg=max((r['alignment_error_deg'] or 0 for r in rows), default=0),
                criterion='完成登台、四轮在台上、未掉台、最终停车、准备登台时偏角≤8°', rows=rows)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--legacy', action='store_true', help='关闭精调并用原接近速度250，复现修改前程序')
    parser.add_argument('--all-sides', action='store_true', help='覆盖擂台四边，默认西侧')
    parser.add_argument('--speeds', type=int, nargs='+', default=[100], help='测试车速百分比，50～300')
    parser.add_argument('--output', type=Path, default=Path('measurements/simulation/climb_angles/latest.json'))
    args = parser.parse_args(argv)
    if any(not 50 <= value <= 300 for value in args.speeds):
        parser.error('车速百分比须在 50～300 之间')
    cfg, robot = load()
    if args.legacy:
        robot['climb_alignment']['enabled'] = False
        robot['climb']['approach_speed'] = 250
        robot['climb']['lift_leading_s'] = 1.0
    logging.getLogger('fightcar').setLevel(logging.INFO)
    rows = []
    for speed in args.speeds:
        for side in ((0,90,180,270) if args.all_sides else (0,)):
            for rear in (False,True):
                for offset in (-.6,0.,.6):
                    for angle in (-60,-45,-30,-15,0,15,30,45,60):
                        rows.append(run_case(cfg,robot,angle,rear=rear,offset=offset,side=side,speed=speed))
            print('已完成：车速 {}%，场地边 {}°，累计 {} 组'.format(speed,side,len(rows)), flush=True)
    result = report(rows)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    print('通过 {}/{}，最大准备偏角 {:.2f}°；结果 {}'.format(
        result['passed'],result['cases'],result['max_alignment_error_deg'],args.output))
    return 0 if result['passed'] == result['cases'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
