"""独立台上试验：只选择ID0，检查邻近1/2，偏边短推一次；不接比赛入口。"""
import argparse
import http.client
import json
import math
from pathlib import Path
import signal
import threading
import time

from fightcar.models import WheelCommand
from fightcar.control.drive import drive_output
from fightcar.edge_stop import STOP, STOP_TIMEOUT_S, gray_inputs, rear_photo_input, load as load_edge, interrupt, stop_and_drain
from fightcar.photo_confirmation import read_batch
from fightcar.selective_geometry import scene, make_plan


def load_config(path):
    c=json.loads(path.read_text(encoding='utf-8-sig'))
    if type(c['target_id']) is not int or c['target_id']!=0 or any(type(v) is not int for v in c['protected_ids']) or not {1,2}.issubset(set(c['protected_ids'])):
        raise ValueError('本试验只允许目标ID0，必须保护ID1、ID2')
    limits={'bumper_width_m':(.1,.6),'camera_front_m':(.01,1.),'camera_rear_m':(0.,1.),
            'camera_pitch_deg':(-45.,45.),'block_edge_m':(.05,.3),'clearance_m':(.02,.2),
            'contact_overlap_m':(.01,.1),'inspect_distance_m':(.3,2.),'standoff_m':(.03,.2),
            'push_probe_m':(.05,.3),'move_step_s':(.03,.2),'turn_step_s':(.03,.2),
            'test_push_s':(.1,2.),'settle_s':(.1,.5),'aim_tolerance_deg':(1.,6.),'max_run_s':(5.,180.)}
    for k,(lo,hi) in limits.items():
        v=c[k]
        if type(v) not in (int,float) or not math.isfinite(v) or not lo<=v<=hi:
            raise ValueError(f'{k}须为{lo}～{hi}范围内数字')
    for k in ('forward_speed','turn_speed'):
        if type(c[k]) is not int or not 1<=c[k]<=512:raise ValueError(k+'须为1～512')
    if c['contact_overlap_m']>=c['block_edge_m']/2:raise ValueError('接触重叠量须小于方块半边长')
    if c['inspect_distance_m']<=c['camera_front_m']+c['block_edge_m']/math.sqrt(2)+c['standoff_m']:
        raise ValueError('观察距离不足以在车头接触前规划')
    return c


class SceneReader:
    def __init__(self,port):
        self.port=port;self.record=None;self.stopping=threading.Event()
        self.thread=threading.Thread(target=self.poll,daemon=True,name='selective-scene')
    def poll(self):
        while not self.stopping.is_set():
            client=http.client.HTTPConnection('127.0.0.1',self.port,timeout=.2)
            try:
                client.request('GET','/api/targets');response=client.getresponse()
                self.record=json.loads(response.read(65536)) if response.status==200 else None
            except (OSError,ValueError,http.client.HTTPException):self.record=None
            finally:client.close()
            self.stopping.wait(.05)
    def __enter__(self):self.thread.start();return self
    def __exit__(self,*exc):self.stopping.set();self.thread.join(.4)


class Trial:
    def __init__(self,cfg,latest,read_photos,apply,forward_sign=1,*,clock=time.monotonic,sleep=time.sleep,log=print):
        self.cfg,self.latest,self.read_photos,self.apply=cfg,latest,read_photos,apply
        self.sign,self.clock,self.sleep,self.log=forward_sign,clock,sleep,log
        self.target=None;self.watched=set();self.chosen=None
        self.deadline=None

    def observation(self):
        if self.clock()>=self.deadline:raise RuntimeError('试验总超时')
        front,rear=self.read_photos()
        if front!=(0,0) or rear!=(0,0):raise RuntimeError(f'光电不满足台内：前{front}、后{rear}，停止试验')
        record=self.latest()
        stamp=None if record is None else record.get('timestamp_s')
        if type(stamp) not in (int,float) or not math.isfinite(stamp) or not 0<=self.clock()-stamp<=.3:
            raise RuntimeError('相机数据缺失或过期，停止试验')
        if record.get('warnings'):raise RuntimeError('视觉存在冲突：'+'；'.join(record['warnings']))
        blocks=scene(record,self.cfg)
        keys={b['key'] for b in blocks}
        if not self.watched.issubset(keys):raise RuntimeError('已观察到的保护方块丢失，不继续试推')
        self.watched.update(b['key'] for b in blocks if set(b['ids']) & set(self.cfg['protected_ids']))
        plan=make_plan(blocks,self.cfg,self.target)
        if plan['status']=='blocked':raise RuntimeError(plan['reason'])
        if self.target is None:self.target=plan['target']['key']
        if self.chosen is not None and plan['status']=='plan':
            choice=next((o for o in plan['options'] if o['desired_x_m']==self.chosen),None)
            if choice is None or not choice['feasible']:raise RuntimeError('原定偏边路径已不满足间隙，停止试验')
            plan['choice']=choice;plan['desired_x_m']=self.chosen
            x,z=plan['target']['point'];plan['aim_deg']=math.degrees(math.atan2(x-self.chosen,z))
        return stamp,plan

    def stopped_observation(self):
        stop_and_drain(self.apply,self.clock,self.sleep)
        after=self.clock()+self.cfg['settle_s']
        end=min(self.deadline,self.clock()+2.)
        previous=None;count=0;point=None
        while self.clock()<end:
            stamp,plan=self.observation()
            if stamp>=after and stamp!=previous:
                current=plan['target']['point']
                count=count+1 if point is None or math.dist(point,current)<=.05 else 1
                previous,point=stamp,current
                if count>=2:return plan
            self.sleep(.02)
        raise RuntimeError('停稳后未获得两帧一致的有效场景')

    def pulse(self,wheels,seconds):
        requested,finish=self.clock(),None
        try:
            while finish is None or self.clock()<finish:
                _,plan=self.observation()  # 光电、目标身份、保护块及几何冲突持续检查。
                if wheels.left*wheels.right<0 and math.hypot(*plan['target']['point'])<plan['body_radius_m']+plan['block_radius_m']+self.cfg['clearance_m']:
                    raise RuntimeError('已经过近，不在接触区域原地纠偏，停止试验')
                if wheels.left*wheels.right<0 and any(math.hypot(*b['point'])<plan['body_radius_m']+plan['block_radius_m']+self.cfg['clearance_m'] for b in plan['obstacles']):
                    raise RuntimeError('附近方块进入旋转扫掠范围，停止转向')
                if self.apply(wheels) and finish is None:finish=self.clock()+seconds
                if finish is None and self.clock()-requested>=STOP_TIMEOUT_S:raise RuntimeError('试验轮控发送超时')
                self.sleep(.02 if finish is None else min(.02,max(0.,finish-self.clock())))
        finally:stop_and_drain(self.apply,self.clock,self.sleep)

    def run(self):
        self.deadline=self.clock()+self.cfg['max_run_s']
        try:
            self.log('独立台上短推试验：只允许ID0；任何观测/保护条件不满足就停车')
            self.log(self.cfg['geometry_note'])
            pushing=False;pushed_s=0.
            while True:
                plan=self.stopped_observation()
                t=plan['target'];distances=', '.join(f"ID{b['ids']}={b['distance_m']*100:.1f}cm" for b in plan['pairs']) or '未见其他方块'
                self.log(f"目标 {t['key']}，中心深度{t['point'][1]*100:.1f}cm；目标到邻块：{distances}")
                if plan['status']=='plan' and self.chosen is None:
                    self.chosen=plan['desired_x_m']
                    self.log('候选方案：'+plan['choice']['label'])
                error=plan['aim_deg']
                if abs(error)>self.cfg['aim_tolerance_deg']:
                    if pushing:raise RuntimeError('试推中目标偏移超限，停止')
                    turn=self.cfg['turn_speed'] if error>0 else -self.cfg['turn_speed']
                    self.log(f'分段修正方向，偏差{error:+.1f}度')
                    self.pulse(WheelCommand(-turn,turn),self.cfg['turn_step_s'])
                    continue
                if plan['status']=='plan' and t['point'][1]<=plan['stop_z_m']:
                    pushing=True
                if pushing and pushed_s>=self.cfg['test_push_s']-1e-9:
                    return True,'单次短推结束，请观察是否只接触ID0；未确认推落'
                duration=min(self.cfg['move_step_s'],self.cfg['test_push_s']-pushed_s) if pushing else self.cfg['move_step_s']
                self.log('短程试推' if pushing else '分段靠近候选位置')
                speed=self.sign*self.cfg['forward_speed']
                self.pulse(WheelCommand(speed,speed),duration)
                if pushing:pushed_s+=duration
        except (ValueError,RuntimeError,KeyError,TypeError) as error:
            return False,str(error)
        finally:stop_and_drain(self.apply,self.clock,self.sleep)


def demo_record():
    return dict(state='live',pose_status='ready',center_geometry=True,timestamp_s=time.monotonic(),warnings=[],
                tags=[{'id':0},{'id':1}],blocks=[
                    dict(id='instance:demo:0',tag_ids=[0],xyz_m=[0,0,.9]),
                    dict(id='instance:demo:1',tag_ids=[1],xyz_m=[.28,0,.9])])


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',type=Path,default=Path('config/selective_push_test.json'))
    parser.add_argument('--hardware',action='store_true',help='控制实车短推一次，默认只做示例规划')
    parser.add_argument('--observe',action='store_true',help='读相机并持续显示方案，不开电机')
    parser.add_argument('--vision-port',type=int,default=8080)
    args=parser.parse_args()
    if args.observe and args.hardware:parser.error('--observe与--hardware不能同时用')
    if not 1<=args.vision_port<=65535:parser.error('端口无效')
    try:
        cfg=load_config(args.config)
        if not args.hardware and not args.observe:
            print(json.dumps(make_plan(scene(demo_record(),cfg),cfg),ensure_ascii=False,indent=2));return 0
        with SceneReader(args.vision_port) as reader:
            deadline=time.monotonic()+3
            while reader.record is None and time.monotonic()<deadline:time.sleep(.05)
            if args.observe:
                while True:
                    try:
                        record=reader.record
                        if record is None or time.monotonic()-record['timestamp_s']>.3:raise RuntimeError('画面未就绪')
                        print(json.dumps(make_plan(scene(record,cfg),cfg),ensure_ascii=False),flush=True)
                    except (ValueError,RuntimeError,KeyError,TypeError) as error:print('暂不规划：'+str(error),flush=True)
                    time.sleep(.3)
            from uptech import UpTech
            for sig in (signal.SIGTERM,signal.SIGHUP):signal.signal(sig,interrupt)
            root=Path(__file__).resolve().parents[1]
            motion=json.loads((root/'config/approach_test.json').read_text(encoding='utf-8-sig'))
            if type(motion.get('forward_sign',1)) is not int or motion.get('forward_sign',1) not in (-1,1):
                raise ValueError('forward_sign须为1或-1')
            edge=load_edge(root/'config/edge_stop.json')
            up=UpTech()
            with gray_inputs(up,edge):
                for channels in ((2,1),(6,4)):
                    rear_photo_input(up,dict(left_io=channels[0],right_io=channels[1]))
                def photos():return read_batch(up,(2,1)),read_batch(up,(6,4))
                with drive_output(up,edge) as apply:
                    trial=Trial(cfg,lambda:reader.record,photos,apply,motion.get('forward_sign',1),log=lambda s:print(s,flush=True))
                    ok,reason=trial.run()
            print('试验停车：'+reason);return 0 if ok else 1
    except KeyboardInterrupt:return 130
    except (OSError,ValueError,RuntimeError,KeyError,TypeError,ImportError) as error:
        print('试验停止：'+str(error));return 1


if __name__=='__main__':raise SystemExit(main())
