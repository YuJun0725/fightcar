"""组合入口：默认从台下执行摆正登台，停车后再检查后光电并启动推块。"""
import argparse
from enum import Enum
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
from threading import Thread
import time
import urllib.request

from fightcar import push_test
from fightcar.platform_state import wait_state
from fightcar.match_platform import PLATFORM_DROPPED, Position
from fightcar.match_log import MatchLog, TracedUpTech, latest_match_log


class MatchTask(Enum):
    CLIMB = "上台"
    PUSH_BLOCK = "推块"


TASK_BY_POSITION = {
    Position.BELOW: MatchTask.CLIMB,
    Position.ON_PLATFORM: MatchTask.PUSH_BLOCK,
}


def load_config(path):
    c=json.loads(path.read_text(encoding='utf-8-sig'))
    for k,lo,hi in [('confirm_s',.05,1),('state_timeout_s',.2,5),('entry_timeout_s',5,180)]:
        v=c[k]
        if type(v) not in (int,float) or not math.isfinite(v) or not lo<=v<=hi:raise ValueError(k+'无效')
    if c['state_timeout_s']<=c['confirm_s']:raise ValueError('状态超时须大于确认时间')
    if not isinstance(c['entry_dir'],str) or not c['entry_dir']:raise ValueError('entry_dir无效')
    e=c['entry']
    for k in ('turn_speed','wall_speed','climb_speed'):
        if type(e[k]) is not int or not 1<=e[k]<=1023:raise ValueError(k+'须为1～1023')
    for k in ('front_near_cm','high_near_cm','rear_near_cm','climb_seconds'):
        if type(e[k]) not in (int,float) or not math.isfinite(e[k]) or e[k]<=0:raise ValueError(k+'无效')
    if e['climb_seconds']>5 or e['turn'] not in ('positive','negative'):raise ValueError('登台时长或转向无效')
    return c


def run_flow(read_state,enter,push,log=print,*,start_on_platform=False,initial_enter=None):
    position = Position.ON_PLATFORM if start_on_platform else Position.BELOW
    climb = initial_enter if initial_enter is not None else enter
    while True:
        task = TASK_BY_POSITION[position]
        if task is MatchTask.CLIMB:
            log(f'任务 · {task.value} · 开始摆正登台')
            if climb() != 0:
                return False, '摆正/登台未成功，未启动推块'
        else:
            log('操作者指定已在台上，跳过登台')
        if read_state() != 'on':
            return False, '后光电未稳定检测到支撑面，未启动推块'
        position = Position.ON_PLATFORM
        task = TASK_BY_POSITION[position]
        log(f'位置 · {position.value} · 任务 · {task.value} · 后光电检查通过，启动触边与掉台保护')
        result = push()
        if result != PLATFORM_DROPPED:
            return result == 0, '台上程序结束（退出码{}）'.format(result)
        log('确认掉台，台上任务与底盘接口已交还，重新登台')
        position = Position.BELOW
        climb = enter


def run_process(command,cwd,timeout=None,stop_after_abort=None,*,completed_codes=(0,),
                trace=None, stage=None):
    options = {}
    if trace is not None:
        options = dict(
            pass_fds=(trace.fd,),
            env=dict(os.environ, FIGHTCAR_MATCH_LOG_FD=str(trace.fd),
                     FIGHTCAR_MATCH_LOG_STAGE=stage),
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        )
        trace.event("subprocess_start", child_stage=stage, command=command, cwd=str(cwd))
    process = subprocess.Popen(command, cwd=str(cwd), **options)
    output = None
    if trace is not None:
        child_trace = MatchLog(trace.fd, stage)

        def forward_output():
            with process.stdout as stream:
                for raw in stream:
                    line = raw.decode("utf-8", errors="replace").rstrip("\r\n")
                    child_trace.event("output", message=line, child_pid=process.pid)
                    print(line, flush=True)

        output = Thread(target=forward_output, daemon=True)
        output.start()
    try:
        result=process.wait(timeout=timeout)
        if result not in completed_codes and stop_after_abort:stop_after_abort()
        return result
    except BaseException as error:
        if trace is not None:
            trace.event("subprocess_error", child_stage=stage, error=repr(error))
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.terminate()
                try:process.wait(timeout=2)
                except subprocess.TimeoutExpired:process.kill();process.wait()
        if stop_after_abort:stop_after_abort()
        raise
    finally:
        if output is not None:
            output.join()
            trace.event("subprocess_exit", child_stage=stage, child_pid=process.pid,
                        exit_code=process.returncode)


def stop_motors(config_file, *, trace=None):
    from board.motor_control import stop
    from uptech import UpTech

    drive = json.loads(config_file.read_text(encoding="utf-8-sig"))["drive"]
    up = UpTech()
    if trace is not None:
        up = TracedUpTech(up, trace)
    up.CDS_Open()
    try:
        stop(up, (drive["left_id"], drive["right_id"]))
    finally:
        up.CDS_Close()


def prepare_v19_entry(source_root, match_config, push_config, config, vision_port, *, trace=None):
    """检查登台文件，提供比赛和独立掉台调试共用的登台入口。"""
    entry_dir = (source_root / config["entry_dir"]).resolve()
    v19_dir = push_config.parent.parent / "library/corner_entry_v19/ceshi/corner_entry"
    script = entry_dir / "entry_v19_for_match.py"
    drive_config = v19_dir / "config/align_test.json"
    for path in (script, v19_dir / "corner_simple_adc3.py", drive_config, push_config):
        if not path.is_file():
            raise FileNotFoundError(f"缺少 v19 登台所需文件：{path}")
    command = [sys.executable, "-u", str(script), "--config", str(match_config),
               "--push-config", str(push_config), "--v19-dir", str(v19_dir),
               "--vision-port", str(vision_port)]

    def enter(*, full_route):
        args = command + ["--full-route"] if full_route else command
        return run_process(args, entry_dir, config["entry_timeout_s"],
                           lambda: stop_motors(drive_config, trace=trace),
                           trace=trace, stage="reentry" if full_route else "initial_entry")

    return enter


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',type=Path,default=Path('config/match_run.json'))
    parser.add_argument('--hardware',action='store_true')
    parser.add_argument('--measure',action='store_true',help='只读IO4/6状态')
    parser.add_argument('--single-push',action='store_true',help='上台后只执行一轮推块')
    parser.add_argument('--start-on-platform',action='store_true',help='明确已在台上时跳过登台；默认从台下开始')
    parser.add_argument('--speed',type=int,help='对准靠近和直推共用的前进控制值')
    parser.add_argument('--push-speed',type=int,help='兼容旧命令，请用 --speed 设置比赛推块速度')
    parser.add_argument('--vision-port',type=int,default=8080)
    push_test.add_block_id_args(parser)
    a=parser.parse_args()
    if a.measure and not a.hardware:parser.error('--measure需要--hardware')
    for value in (a.speed,a.push_speed):
        if value is not None and not 1<=value<=512:parser.error('速度须为1～512')
    if not 1<=a.vision_port<=65535:parser.error('视觉端口无效')
    path = latest_match_log()
    try:
        with MatchLog.open(path) as trace:
            print(f"比赛日志 · {path}", flush=True)
            trace.event("run_start", options=vars(a))
            result = None
            try:
                result = run_match(a, trace)
                return result
            finally:
                trace.event("run_end", exit_code=result)
    except (OSError, RuntimeError) as error:
        print(f"比赛日志或流程启动失败 · {error}", flush=True)
        return 1


def run_match(a, trace):
    def log(message):
        trace.event("flow", message=message)
        print(message, flush=True)

    try:
        config_path=a.config.resolve();cfg=load_config(config_path)
        trace.event("match_config", config=cfg)
        root=Path(__file__).resolve().parents[1]
        config_dir = root / 'config'
        if not config_dir.is_dir():
            config_dir = root.parent / 'config'
        approach_config = config_dir / 'approach_test.json'
        if a.enemy_tag_id is not None or a.neutral_tag_id is not None:
            push_test.load_motion_config(approach_config, enemy_tag_id=a.enemy_tag_id,
                                         neutral_tag_id=a.neutral_tag_id)
        if not a.hardware:
            ok,reason=run_flow(lambda:'on',lambda:0,lambda:0,log,start_on_platform=a.start_on_platform)
            log('仅流程模拟：'+reason);return 0 if ok else 1
        from fightcar.edge_stop import gray_inputs,rear_photo_input
        from fightcar.photo_confirmation import read_batch
        from uptech import UpTech
        push_config = config_dir / 'push_test.json'
        pc=push_test.load_config(push_config);rear=pc['rear_platform']
        for sig in (signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, lambda *args: (_ for _ in ()).throw(KeyboardInterrupt()))
        # 每次读取状态都关闭接口后再交给下一进程，避免两个SDK同时占用总线。
        def read_state():
            up=TracedUpTech(UpTech(), trace)
            with gray_inputs(up,{}):
                rear_photo_input(up,rear)
                channels = rear['left_io'], rear['right_io']
                def read():
                    levels = read_batch(up, channels)
                    trace.event("support_sample", io=dict(zip(channels, levels)),
                                on_level=rear['on_level'])
                    return levels
                state = wait_state(read,on_level=rear['on_level'],confirm_s=cfg['confirm_s'],timeout_s=cfg['state_timeout_s'])
                trace.event("support_decision", state=state)
                return state
        if a.measure:
            while True:
                print('后光电反馈：'+read_state()+'（on仅表示检测到近处表面，不证明已登台）',flush=True)
                time.sleep(.2)
        with urllib.request.urlopen(f'http://127.0.0.1:{a.vision_port}/api/targets',timeout=2) as response:
            camera=json.load(response)
        stamp=camera.get('timestamp_s')
        trace.event("vision_startup", state=camera.get('state'), pose_status=camera.get('pose_status'),
                    center_geometry=camera.get('center_geometry'), frame_timestamp_s=stamp,
                    frame_age_ms=(time.monotonic()-stamp)*1000 if type(stamp) in (int,float) else None)
        if (camera.get('state')!='live' or camera.get('pose_status')!='ready' or not camera.get('center_geometry')
                or type(stamp) not in (int,float) or not 0<=time.monotonic()-stamp<=push_test.approach.MAX_FRAME_AGE_S):
            raise RuntimeError('相机识别服务未就绪，请先启动相机预览')
        enter = prepare_v19_entry(root, config_path, push_config, cfg, a.vision_port, trace=trace)

        def push():
            command = [sys.executable, '-u', '-m', 'fightcar.push_test', '--hardware', '--match-protection',
                       '--vision-port', str(a.vision_port), '--config', str(push_config),
                       '--approach-config', str(approach_config),
                       '--edge-config', str(config_dir / 'edge_stop.json')]
            if not a.single_push:command.append('--loop')
            if a.speed is not None:command+=['--speed',str(a.speed)]
            if a.enemy_tag_id is not None:
                command.extend(('--enemy-tag-id', str(a.enemy_tag_id)))
            if a.neutral_tag_id is not None:
                command.extend(('--neutral-tag-id', str(a.neutral_tag_id)))
            return run_process(command, root,
                               stop_after_abort=lambda: stop_motors(config_dir / 'edge_stop.json', trace=trace),
                               completed_codes=(0, PLATFORM_DROPPED), trace=trace, stage="platform")
        ok, reason = run_flow(read_state, lambda: enter(full_route=True), push, log=log,
                              start_on_platform=a.start_on_platform,
                              initial_enter=lambda: enter(full_route=False))
        log(reason);return 0 if ok else 1
    except KeyboardInterrupt:
        trace.event("interrupted")
        return 130
    except (OSError,RuntimeError,ValueError,KeyError,ImportError,subprocess.TimeoutExpired) as error:
        trace.event("run_error", error=repr(error))
        print('组合流程停止：'+str(error));return 1


if __name__=='__main__':raise SystemExit(main())
