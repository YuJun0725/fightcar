"""在corner_simple_copy.py所在目录运行，沿用其轮向和标定，上台后只复核后光电。"""
import argparse
import json
from pathlib import Path
import signal
from types import SimpleNamespace

import corner_simple_copy as entry
import fightcar
from fightcar.platform_state import wait_state


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',type=Path,required=True)
    parser.add_argument('--push-config',type=Path,required=True)
    args=parser.parse_args()
    config=json.loads(args.config.read_text(encoding='utf-8-sig'))
    rear=json.loads(args.push_config.read_text(encoding='utf-8-sig'))['rear_platform']
    options=SimpleNamespace(**config['entry'])
    base=Path(__file__).resolve().parent
    fightcar.__path__.append(str(base.parent/'fightcar'))
    from fightcar.match_log import MatchLog, TracedUpTech, trace_wheels

    alignment=entry.align.load(base/'config/align_test.json')
    ascent=entry.climb.load(base/'config/climb_after_align.json')
    cfg=entry.corner.load(base/'config/corner_entry.json',alignment,ascent)
    cfg['turn_speed']=options.turn_speed
    entry.corner.require_distance_origins(cfg,alignment)
    from uptech import UpTech
    for sig in (signal.SIGTERM,signal.SIGHUP):signal.signal(sig,entry.align.interrupt)
    trace = MatchLog.inherited()
    up=UpTech()
    if trace is not None:
        trace.event("entry_config", options=vars(options), route=cfg, alignment=alignment, ascent=ascent)
        up = TracedUpTech(up, trace)
    with entry.align.sensor_inputs(up,alignment):
        print('按台下出发，摆正/靠墙/登台期间忽略后方IO4、IO6',flush=True)
        read=entry.corner.range_reader(up,cfg,alignment,ascent)
        with entry.align.drive_output(up,alignment) as apply:
            if trace is not None:
                apply = trace_wheels(apply, trace)
            entry.run(options,cfg,alignment,ascent,read,apply)
        for ch in (rear['left_io'],rear['right_io']):up.ADC_IO_SetIOMode(ch,0)
        def read_rear():
            values=up.ADC_IO_GetAllInputLevel()
            return values[rear['left_io']],values[rear['right_io']]
        def state():return wait_state(read_rear,on_level=rear['on_level'],confirm_s=config['confirm_s'],timeout_s=config['state_timeout_s'])
        after=state()
        if trace is not None:
            trace.event("support_decision", state=after)
        print('定时登台并停车后，后光电状态：'+after,flush=True)
        if after!='on':raise RuntimeError('登台后未稳定检测到后方支撑面，不进入推块')
    return 0


if __name__=='__main__':
    try:raise SystemExit(main())
    except KeyboardInterrupt:raise SystemExit(130)
    except (OSError,RuntimeError,ValueError,KeyError) as error:
        print('组合登台停止：'+str(error),flush=True)
        raise SystemExit(1)
