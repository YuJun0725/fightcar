"""组合入口：默认从台下执行摆正登台，停车后再检查后光电并启动推块。"""
import argparse
import json
import math
from pathlib import Path
import signal
import subprocess
import sys
import time
import urllib.request

from fightcar.platform_state import wait_state
from fightcar.match_platform import PLATFORM_DROPPED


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


def run_flow(read_state,enter,push,log=print,*,start_on_platform=False):
    while True:
        if not start_on_platform:
            log('开始摆正登台')
            if enter() != 0:
                return False, '摆正/登台未成功，未启动推块'
        else:
            log('操作者指定已在台上，跳过登台')
        if read_state() != 'on':
            return False, '后光电未稳定检测到支撑面，未启动推块'
        log('后光电检查通过，进入台上任务并启动触边与掉台保护')
        result = push()
        if result != PLATFORM_DROPPED:
            return result == 0, '台上程序结束（退出码{}）'.format(result)
        log('确认掉台，台上任务与底盘接口已交还，重新登台')
        start_on_platform = False


def run_process(command,cwd,timeout=None,stop_after_abort=None,*,completed_codes=(0,)):
    process=subprocess.Popen(command,cwd=str(cwd))
    try:
        result=process.wait(timeout=timeout)
        if result not in completed_codes and stop_after_abort:stop_after_abort()
        return result
    except BaseException:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.terminate()
                try:process.wait(timeout=2)
                except subprocess.TimeoutExpired:process.kill();process.wait()
        if stop_after_abort:stop_after_abort()
        raise


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',type=Path,default=Path('config/match_run.json'))
    parser.add_argument('--hardware',action='store_true')
    parser.add_argument('--measure',action='store_true',help='只读IO4/6状态')
    parser.add_argument('--single-push',action='store_true',help='上台后只执行一轮推块')
    parser.add_argument('--start-on-platform',action='store_true',help='明确已在台上时跳过登台；默认从台下开始')
    parser.add_argument('--speed',type=int)
    parser.add_argument('--push-speed',type=int)
    parser.add_argument('--vision-port',type=int,default=8080)
    a=parser.parse_args()
    if a.measure and not a.hardware:parser.error('--measure需要--hardware')
    for value in (a.speed,a.push_speed):
        if value is not None and not 1<=value<=512:parser.error('速度须为1～512')
    if not 1<=a.vision_port<=65535:parser.error('视觉端口无效')
    try:
        config_path=a.config.resolve();cfg=load_config(config_path)
        if not a.hardware:
            ok,reason=run_flow(lambda:'on',lambda:0,lambda:0,start_on_platform=a.start_on_platform)
            print('仅流程模拟：'+reason);return 0 if ok else 1
        root=Path(__file__).resolve().parents[1]
        config_dir = root / 'config'
        if not config_dir.is_dir():
            config_dir = root.parent / 'config'
        from fightcar import push_test
        from fightcar.edge_stop import gray_inputs,rear_photo_input
        from fightcar.photo_confirmation import read_batch
        from uptech import UpTech
        push_config = config_dir / 'push_test.json'
        pc=push_test.load_config(push_config);rear=pc['rear_platform']
        # 每次读取状态都关闭接口后再交给下一进程，避免两个SDK同时占用总线。
        def read_state():
            up=UpTech()
            with gray_inputs(up,{}):
                rear_photo_input(up,rear)
                read=lambda:read_batch(up,(rear['left_io'],rear['right_io']))
                return wait_state(read,on_level=rear['on_level'],confirm_s=cfg['confirm_s'],timeout_s=cfg['state_timeout_s'])
        if a.measure:
            while True:
                print('后光电反馈：'+read_state()+'（on仅表示检测到近处表面，不证明已登台）',flush=True)
                time.sleep(.2)
        with urllib.request.urlopen(f'http://127.0.0.1:{a.vision_port}/api/targets',timeout=2) as response:
            camera=json.load(response)
        stamp=camera.get('timestamp_s')
        if (camera.get('state')!='live' or camera.get('pose_status')!='ready' or not camera.get('center_geometry')
                or type(stamp) not in (int,float) or not 0<=time.monotonic()-stamp<=push_test.approach.MAX_FRAME_AGE_S):
            raise RuntimeError('相机识别服务未就绪，请先启动相机预览')
        entry_dir=(root/cfg['entry_dir']).resolve()
        def stop_motors(config_file):
            from board.motor_control import stop
            drive=json.loads(config_file.read_text())['drive']
            up=UpTech();up.CDS_Open()
            try:stop(up,(drive['left_id'],drive['right_id']))
            finally:up.CDS_Close()
        def enter():
            for name in ('entry_for_match.py','corner_simple_copy.py'):
                if not (entry_dir/name).is_file():raise RuntimeError('缺少登台脚本：'+str(entry_dir/name))
            return run_process([sys.executable,'-u',str(entry_dir/'entry_for_match.py'),'--config',str(config_path),
                                '--push-config',str(push_config)],entry_dir,cfg['entry_timeout_s'],
                               lambda:stop_motors(entry_dir/'config/align_test.json'))
        def push():
            command = [sys.executable, '-u', '-m', 'fightcar.push_test', '--hardware', '--match-protection',
                       '--vision-port', str(a.vision_port), '--config', str(push_config),
                       '--approach-config', str(config_dir / 'approach_test.json'),
                       '--edge-config', str(config_dir / 'edge_stop.json')]
            if not a.single_push:command.append('--loop')
            if a.speed is not None:command+=['--speed',str(a.speed)]
            if a.push_speed is not None:command+=['--push-speed',str(a.push_speed)]
            return run_process(command, root, stop_after_abort=lambda: stop_motors(config_dir / 'edge_stop.json'),
                               completed_codes=(0, PLATFORM_DROPPED))
        for sig in (signal.SIGTERM,signal.SIGHUP):signal.signal(sig,lambda *args:(_ for _ in ()).throw(KeyboardInterrupt()))
        ok,reason=run_flow(read_state,enter,push,log=lambda s:print(s,flush=True),start_on_platform=a.start_on_platform)
        print(reason);return 0 if ok else 1
    except KeyboardInterrupt:return 130
    except (OSError,RuntimeError,ValueError,KeyError,subprocess.TimeoutExpired) as error:
        print('组合流程停止：'+str(error));return 1


if __name__=='__main__':raise SystemExit(main())
