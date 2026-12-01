"""电脑端3D运动学仿真；--headless 可不打开窗口运行同一场景。"""

import argparse
import logging
from pathlib import Path

from .config import load
from .session import Session


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, help='机器人配置，默认 config/robot.json')
    parser.add_argument('--sim-config', type=Path, help='场景参数，默认 config/simulation.json')
    parser.add_argument('--scenario', default='mission', help='mission/front/rear/climb-angled/climb-rear-angled/approach/follow/push/push-angled/edge/no-target')
    parser.add_argument('--climb-angle', type=float, help='斜角登台初始偏角（-90～90度，正角向左）')
    parser.add_argument('--task', choices=('mission','climb','approach','follow','push'), help='覆盖场景默认任务')
    parser.add_argument('--vision', choices=('ideal','rendered'), default='ideal', help='理想几何位置 / 真实画面AprilTag识别')
    layout = parser.add_mutually_exclusive_group()
    layout.add_argument('--random-blocks', dest='randomize', action='store_true', default=None,
                        help='随机摆放方块（默认跟随仿真配置）')
    layout.add_argument('--fixed-blocks', dest='randomize', action='store_false', help='使用原固定测试布局')
    parser.add_argument('--seed', type=int, help='复现随机布局的编号；窗口打开后的第一组使用此编号')
    parser.add_argument('--headless', action='store_true', help='离线快速运行，不打开操作窗口')
    parser.add_argument('--summary', type=Path, help='将结果和状态转换保存为JSON')
    parser.add_argument('--screenshot', type=Path, help='保存最终3D画面；需要3D依赖')
    parser.add_argument('--auto-start', action='store_true', help='窗口打开后自动开始')
    parser.add_argument('--auto-close', action='store_true', help='任务结束后关闭窗口，供自动检查使用')
    parser.add_argument('--quiet', action='store_true', help='只显示警告和最终结果')
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO,
                        format='%(asctime)s %(levelname)s %(message)s')
    for handler in logging.getLogger().handlers:
        handler.setLevel(logging.WARNING if args.quiet else logging.INFO)
    try:
        cfg, robot = load(args.sim_config, args.config)
        if args.scenario not in cfg['scenarios']:
            raise ValueError('未知场景：'+args.scenario)
        if args.climb_angle is not None:
            from .config import angled_config
            cfg = angled_config(cfg, args.scenario, args.climb_angle)
        if not args.headless:
            from .window import Window
            window = Window(cfg, robot, args)
            window.run()
            return window.session.result or 0
        scene = None
        try:
            session = Session(cfg,robot,args.scenario,args.task,randomize=args.randomize,seed=args.seed)
            if args.vision == 'rendered' or args.screenshot:
                from .scene import Scene
                scene = Scene(session.world)
                if args.vision == 'rendered':
                    from .vision import VirtualPositions
                    session.source = VirtualPositions(session.world,scene.camera_image)
            result = session.run()
            if args.summary:
                session.save(args.summary)
            if args.screenshot:
                args.screenshot.parent.mkdir(parents=True,exist_ok=True)
                scene.save(args.screenshot)
            s = session.summary()
            print('result={result} phase={phase} time={simulation_time_s}s fell={fell} final_wheels={final_wheels}'.format(**s))
            print('layout={} seed={}'.format(s['layout']['mode'],s['layout']['seed']))
            if s['push_report']:
                print('push_outcome={} dropped_blocks={}'.format(s['push_report']['outcome'], s['dropped_blocks']))
            return result
        finally:
            if scene is not None:
                scene.close()
    except ValueError as error:
        parser.error(str(error))
    except (ImportError, OSError) as error:
        parser.error(str(error)+'\n3D依赖安装：.venv-sim\\Scripts\\python.exe -m pip install -r src/simulation/requirements.txt')


if __name__ == '__main__':
    raise SystemExit(main())
