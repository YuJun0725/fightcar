"""独立围栏视觉摆正：只用图像边线角度，默认只观察，--hardware 才转动。"""
import argparse
import base64
from collections import deque
from dataclasses import dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import signal
from statistics import median
import threading
import time

from fightcar.models import WheelCommand
from fightcar.vision.wall_line import detect_wall, annotate

STOP = WheelCommand()
PERIOD_S = .02
MAX_AGE_S = .5


@dataclass(frozen=True)
class Observation:
    sequence: int
    timestamp: float
    result: object


def load_config(path):
    cfg=json.loads(path.read_text(encoding='utf-8-sig'))
    d,c=cfg['detector'],cfg['control']
    roi=d['roi']
    if len(roi)!=4 or not all(type(x) in (int,float) and math.isfinite(x) for x in roi):
        raise ValueError('roi须为4个有限小数')
    if not (0<=roi[0]<roi[2]<=1 and 0<=roi[1]<roi[3]<=1):raise ValueError('roi范围无效')
    def number(data,key,low,high,integer=False):
        v=data[key]
        if type(v) not in ((int,) if integer else (int,float)) or not math.isfinite(v) or not low<=v<=high:
            raise ValueError(f'{key}须在{low}～{high}之间')
    for key,low,high in [('dark_max',1,254),('contrast_min',1,200),('min_support',.1,1),
                         ('min_span_fraction',.1,1),('max_angle_deg',5,60)]:number(d,key,low,high)
    number(d,'work_width',320,1280,True)
    for key,low,high in [('target_angle_deg',-30,30),('tolerance_deg',.1,10),('stable_band_deg',.1,10),
                         ('turn_s',.03,.5),('settle_s',.15,2),('lost_line_timeout_s',.5,10),('timeout_s',2,120)]:number(c,key,low,high)
    number(c,'turn_speed',1,512,True);number(c,'confirm_frames',2,10,True)
    if type(c['turn_sign']) is not int or c['turn_sign'] not in (-1,1):raise ValueError('turn_sign须为1或-1')
    drive=cfg['drive']
    number(drive,'left_id',1,253,True);number(drive,'right_id',1,253,True);number(drive,'refresh_s',.05,1)
    if drive['left_id']==drive['right_id'] or type(drive['reverse']) is not bool:raise ValueError('电机ID/方向配置无效')
    return cfg


def stop(apply, clock, sleep):
    start=clock()
    while not apply(STOP):
        if clock()-start>1.:raise TimeoutError('停车指令发送超时')
        sleep(PERIOD_S)


def run_alignment(cfg, read, apply, *, clock=time.monotonic, sleep=time.sleep, log=print):
    """短转后停车取新图；没有有效视觉时保持停车，不读取其他传感器。"""
    c=cfg['control'];start=clock();state='stopping'
    stop_at=ready=requested=None;pulse_s=c['turn_s']
    sequence=None;samples=deque(maxlen=c['confirm_frames'])
    last_valid=start;previous_error=None;worse=0;wheels=STOP
    try:
        while clock()-start<c['timeout_s']:
            now=clock();obs=read()
            fresh=obs is not None and 0<=now-obs.timestamp<=MAX_AGE_S
            if not fresh:
                stop(apply,clock,sleep)
                state='stopping';samples.clear()
                if now-last_valid>=c['lost_line_timeout_s']:
                    return False,'未收到新鲜相机画面，已停车'
                sleep(PERIOD_S);continue
            result=obs.result
            if result.angle_deg is not None:last_valid=now
            elif now-last_valid>=c['lost_line_timeout_s']:
                return False,'边线持续无效：'+result.reason
            if state=='turn':
                if ready is not None and now-ready>=pulse_s:
                    state='stopping'
                else:
                    if apply(wheels) and ready is None:ready=clock()
                    if ready is None and clock()-requested>1.:raise TimeoutError('转向指令发送超时')
                    sleep(PERIOD_S);continue
            if state=='stopping':
                if apply(STOP):
                    stop_at=clock();state='observe';sequence=obs.sequence;samples.clear()
                    log('停车观察：等待停稳后的新画面')
            else:
                apply(STOP)
                if obs.timestamp>=stop_at+c['settle_s'] and obs.sequence!=sequence:
                    sequence=obs.sequence
                    if result.angle_deg is None:
                        samples.clear()
                    else:
                        samples.append(result.angle_deg)
                    if len(samples)==c['confirm_frames'] and max(samples)-min(samples)<=c['stable_band_deg']:
                        angle=median(samples);error=angle-c['target_angle_deg']
                        log(f'图像角度{angle:+.2f}°，目标{c["target_angle_deg"]:+.2f}°，偏差{error:+.2f}°')
                        if abs(error)<=c['tolerance_deg']:
                            return True,'图像边线已进入对准范围，已停车'
                        worse=worse+1 if previous_error is not None and error*previous_error>0 and abs(error)>abs(previous_error)+2 else 0
                        if worse>=2:return False,'连续转动后偏差增大，请检查turn_sign或边线选择'
                        previous_error=error
                        pulse_s=c['turn_s']*min(1.,max(.25,abs(error)/8.))
                        speed=c['turn_speed']*c['turn_sign']*(1 if error>0 else -1)
                        wheels=WheelCommand(speed,-speed)
                        state='turn';requested=clock();ready=None;samples.clear()
                        log(f'短转：左右目标{speed}/{-speed}，发完后持续{pulse_s:.3f}秒')
            sleep(PERIOD_S)
        return False,'视觉摆正超时，已停车'
    finally:
        stop(apply,clock,sleep)


class Panel:
    def __init__(self):
        self.lock=threading.Lock();self.observation=None;self.jpeg=None;self.error=None;self.message='等待相机'
    def read(self):
        with self.lock:
            if self.error:raise RuntimeError(self.error)
            return self.observation
    def log(self, message):
        with self.lock:self.message=message
        print(message,flush=True)
    def snapshot(self):
        with self.lock:
            obs=self.observation
            fresh=obs is not None and 0<=time.monotonic()-obs.timestamp<=MAX_AGE_S and not self.error
            return dict(message=self.error or self.message, angle=obs.result.angle_deg if fresh else None,
                        confidence=obs.result.confidence if fresh else 0, reason=obs.result.reason if fresh else '画面未就绪或过期',
                        image=self.jpeg, fresh=fresh)


PAGE='''<!doctype html><meta charset="utf-8"><title>围栏视觉摆正</title>
<style>body{font:18px system-ui;max-width:960px;margin:24px auto;padding:0 16px}img{width:100%;max-width:900px}#status{padding:12px;background:#f3f3f3}</style>
<h2>围栏视觉摆正测试</h2><p>显示的是图像边线角度，不是真实偏航角。页面只读，电机由终端控制。</p>
<p id="status">等待画面</p><img id="image"><script>
async function tick(){try{const r=await fetch('/api/frame',{cache:'no-store'});const d=await r.json();
document.querySelector('#status').textContent=d.message+' | 图像角度 '+(d.angle===null?'--':d.angle.toFixed(2)+'°')+' | '+d.reason;
if(d.image)document.querySelector('#image').src=d.image;
}catch(e){document.querySelector('#status').textContent='程序连接中断';}setTimeout(tick,200);}tick();</script>'''


def start_server(panel, port):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path=='/':body=PAGE.encode();kind='text/html; charset=utf-8';status=200
            elif self.path=='/api/frame':body=json.dumps(panel.snapshot(),ensure_ascii=False,allow_nan=False).encode();kind='application/json; charset=utf-8';status=200
            else:body=b'Not found';kind='text/plain';status=404
            self.send_response(status);self.send_header('Content-Type',kind);self.send_header('Content-Length',str(len(body)));self.send_header('Cache-Control','no-store');self.end_headers()
            try:self.wfile.write(body)
            except (BrokenPipeError,ConnectionResetError):pass
        def log_message(self,*args):pass
    server=ThreadingHTTPServer(('127.0.0.1',port),Handler)
    threading.Thread(target=server.serve_forever,kwargs={'poll_interval':.1},daemon=True).start()
    return server


def camera_worker(camera, cfg, panel, stopping):
    import cv2
    import numpy as np
    from fightcar.vision.capture import LatestFrameCapture
    cv2.setNumThreads(1)
    capture=LatestFrameCapture(cv2,camera,stopping).start()
    sequence=0;maps=None
    try:
        while not stopping.is_set():
            frame=capture.wait_latest(sequence,.1)
            if frame is None:continue
            sequence=frame.sequence;image=frame.image
            calibration=camera.get('calibration')
            if calibration:
                size=tuple(calibration['image_size'])
                if (image.shape[1],image.shape[0])!=size:raise ValueError('相机分辨率与标定不符')
                if maps is None:
                    matrix=np.asarray(calibration['camera_matrix'],float);dist=np.asarray(calibration['dist_coeffs'],float)
                    maps=cv2.initUndistortRectifyMap(matrix,dist,None,matrix,size,cv2.CV_32FC1)
                image=cv2.remap(image,*maps,cv2.INTER_LINEAR)
            result,small=detect_wall(image,cfg['detector'])
            annotated=annotate(small,result,cfg['detector'],cfg['control']['target_angle_deg'])
            ok,jpeg=cv2.imencode('.jpg',annotated,[cv2.IMWRITE_JPEG_QUALITY,75])
            def publish():
                with panel.lock:
                    panel.observation=Observation(sequence,frame.timestamp_s,result)
                    if ok:panel.jpeg='data:image/jpeg;base64,'+base64.b64encode(jpeg).decode()
            capture.commit(publish)
    except Exception as error:
        with panel.lock:panel.error=str(error);panel.observation=None
    finally:
        try:capture.close()
        except Exception as error:
            with panel.lock:panel.error=str(error);panel.observation=None


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',type=Path,default=Path('config/wall_align_test.json'))
    parser.add_argument('--camera-config',type=Path,default=Path('config/vision.json'))
    parser.add_argument('--camera',help='摄像头编号或设备路径')
    parser.add_argument('--hardware',action='store_true',help='只用视觉控制两侧轮子原地转动')
    parser.add_argument('--speed',type=int,help='覆盖转向控制值')
    parser.add_argument('--target-angle',type=float,help='正对时图像边线参考角度，默认0')
    parser.add_argument('--flip-turn',action='store_true',help='反转图像偏差到轮速的符号')
    parser.add_argument('--port',type=int,default=8082,help='只读网页的本机监听端口')
    parser.add_argument('--image',type=Path,help='只检测一张图片；不套用小车相机内参')
    parser.add_argument('--output',type=Path,help='图片模式的标注输出路径')
    args=parser.parse_args()
    if args.image and args.hardware:parser.error('图片模式不能控制电机')
    if not 1<=args.port<=65535:parser.error('端口须为1～65535')
    cfg=load_config(args.config)
    if args.speed is not None:
        if not 1<=args.speed<=512:parser.error('--speed须为1～512')
        cfg['control']['turn_speed']=args.speed
    if args.target_angle is not None:
        if not math.isfinite(args.target_angle) or abs(args.target_angle)>30:parser.error('目标角度须为-30～30')
        cfg['control']['target_angle_deg']=args.target_angle
    if args.flip_turn:cfg['control']['turn_sign']*=-1
    if args.image:
        import cv2
        import numpy as np
        image=cv2.imdecode(np.fromfile(str(args.image),np.uint8),cv2.IMREAD_COLOR)
        if image is None:raise ValueError('无法读取图片')
        result,small=detect_wall(image,cfg['detector'])
        print(json.dumps(result.__dict__,ensure_ascii=False))
        if args.output:
            args.output.parent.mkdir(parents=True,exist_ok=True)
            ok,data=cv2.imencode(args.output.suffix or '.jpg',annotate(small,result,cfg['detector'],cfg['control']['target_angle_deg']))
            if not ok:raise ValueError('无法编码标注图')
            args.output.write_bytes(data.tobytes())
        return 0 if result.angle_deg is not None else 1
    camera=json.loads(args.camera_config.read_text(encoding='utf-8-sig'))['camera']
    if args.camera is not None:camera['source']=int(args.camera) if args.camera.isdecimal() else args.camera
    if isinstance(camera['source'],str) and camera['source'].isdecimal():camera['source']=int(camera['source'])
    panel=Panel();stopping=threading.Event();server=start_server(panel,args.port)
    worker=threading.Thread(target=camera_worker,args=(camera,cfg,panel,stopping),daemon=True)
    def interrupt(*_):raise KeyboardInterrupt()
    for sig in (signal.SIGTERM,signal.SIGHUP) if hasattr(signal,'SIGHUP') else (signal.SIGTERM,):signal.signal(sig,interrupt)
    worker.start()
    try:
        panel.log(f'只读预览：http://127.0.0.1:{args.port}；'+('实车视觉摆正' if args.hardware else '仅观察，不控制电机'))
        startup=time.monotonic()
        while panel.read() is None:
            if time.monotonic()-startup>5:raise TimeoutError('相机启动超时')
            time.sleep(PERIOD_S)
        if args.hardware:
            from uptech import UpTech
            from fightcar.control.drive import drive_output
            with drive_output(UpTech(),cfg) as apply:
                success,reason=run_alignment(cfg,panel.read,apply,log=panel.log)
            panel.log(reason)
            return 0 if success else 1
        while True:
            obs=panel.read()
            if obs is not None and time.monotonic()-obs.timestamp<=MAX_AGE_S:
                angle=obs.result.angle_deg
                panel.log(obs.result.reason if angle is None else f'图像角度{angle:+.2f}°，偏差{angle-cfg["control"]["target_angle_deg"]:+.2f}°，置信度{obs.result.confidence:.2f}')
            else:panel.log('相机画面过期，当前角度不可用')
            time.sleep(.5)
    finally:
        stopping.set();worker.join(2.5);server.shutdown();server.server_close()


if __name__=='__main__':
    try:raise SystemExit(main())
    except KeyboardInterrupt:print('已退出')
    except (OSError,RuntimeError,ValueError,KeyError,TypeError,ImportError) as error:
        print('视觉摆正测试结束：'+str(error));raise SystemExit(1)
