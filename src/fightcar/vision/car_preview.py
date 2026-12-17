"""Read-only car detection preview; no motor interfaces or movement commands."""
import argparse
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import signal
import threading
import time

from .car_detector import CarDetector, annotate
from .preprocessing import FramePreprocessor

PAGE = r'''<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>FightCar 目标识别</title><style>
body{font:18px sans-serif;max-width:1166px;margin:24px auto;padding:0 16px;color:#222}
img{width:100%;background:#ddd}pre{white-space:pre-wrap;font:16px sans-serif}
</style><h2>FightCar · 目标识别</h2><p>鲁班猫本机推理 · 仅预览，不控制电机</p>
<img id="image" alt="等待相机"><pre id="status">等待识别结果……</pre>
<script>let previous='';async function update(){try{
const r=await fetch('/api/detections?t='+Date.now(),{cache:'no-store'}),s=await r.json();
document.getElementById('status').textContent=s.ok?
`采集 ${s.capture_fps.toFixed(1)} fps · 识别 ${s.detect_fps.toFixed(1)} fps · 推理 ${s.inference_ms.toFixed(0)} ms · 数据年龄 ${(s.age_s*1000).toFixed(0)} ms\n`+
(s.block_frame?'Tag ID '+(s.block_frame.tags.map(t=>t.id).join(', ')||'无')+' · 绑定 '+s.block_frame.binding+'\n':'')+
((s.detections||s.targets).map(t=>`${t.class_name} 评分 ${t.confidence.toFixed(2)} · 中心像素 ${t.center_px.map(Math.round).join(', ')}`).join('\n')||'当前未检测到目标'):
(s.error||'等待新鲜画面');
if(s.ok){const f=await fetch('/frame.jpg?t='+Date.now(),{cache:'no-store'});if(!f.ok)throw Error('等待相机');
const next=URL.createObjectURL(await f.blob());document.getElementById('image').src=next;
document.getElementById('image').style.opacity=1;if(previous)URL.revokeObjectURL(previous);previous=next;
}else{document.getElementById('image').style.opacity=.4;}
}catch(e){document.getElementById('status').textContent='连接中断或相机暂不可用';document.getElementById('image').style.opacity=.4;}
setTimeout(update,__INTERVAL__);}update();</script></html>'''


class Camera:
    def __init__(self, config, preprocessing, stopping):
        self.config, self.preprocessing, self.stopping = config, preprocessing, stopping
        self.condition = threading.Condition()
        self.latest, self.error, self.sequence = None, None, 0
        self.thread = threading.Thread(target=self.run, name='car-camera', daemon=True)

    def run(self):
        import cv2
        capture = None
        try:
            capture = cv2.VideoCapture(self.config['camera'], cv2.CAP_V4L2)
            if not capture.isOpened():
                raise RuntimeError('无法打开相机，请先停止其他相机服务')
            mode = self.preprocessing.config['input_mode']
            capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*mode['fourcc']))
            for prop, value in [(cv2.CAP_PROP_FRAME_WIDTH, mode['width']),
                                (cv2.CAP_PROP_FRAME_HEIGHT, mode['height']),
                                (cv2.CAP_PROP_FPS, self.config['camera_fps']),
                                (cv2.CAP_PROP_BUFFERSIZE, 1)]:
                capture.set(prop, value)
            self.preprocessing.check_capture(capture)
            samples = deque(maxlen=60)
            while not self.stopping.is_set():
                timestamp = time.monotonic()
                ok, image = capture.read()
                if not ok or image is None:
                    raise RuntimeError('相机读帧失败')
                if image.shape[1::-1] != self.preprocessing.input_size:
                    raise RuntimeError('相机分辨率与训练预处理不符')
                samples.append(timestamp)
                fps = (len(samples)-1)/(samples[-1]-samples[0]) if len(samples)>1 and samples[-1]>samples[0] else 0.
                with self.condition:
                    self.sequence += 1
                    self.latest = (self.sequence, timestamp, image.copy(), fps)
                    self.condition.notify_all()
        except Exception as error:
            with self.condition:
                self.error, self.latest = str(error), None
                self.condition.notify_all()
        finally:
            if capture is not None:
                capture.release()

    def wait(self, after):
        with self.condition:
            self.condition.wait_for(lambda: self.error or self.stopping.is_set() or
                                    (self.latest and self.latest[0] > after), timeout=.5)
            if self.error:
                raise RuntimeError(self.error)
            return self.latest if self.latest and self.latest[0] > after else None


class Preview:
    def __init__(self, config, camera):
        self.config, self.camera = config, camera
        self.lock = threading.Lock()
        self.result = self.jpeg = None
        self.error = None
        preview = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                path = self.path.split('?', 1)[0]
                state, jpeg = preview.snapshot()
                if path == '/':
                    body = PAGE.replace('__INTERVAL__', str(round(1000/config['preview_fps']))).encode('utf-8')
                    code, content_type = 200, 'text/html; charset=utf-8'
                elif path == '/api/detections':
                    body = json.dumps(state, ensure_ascii=False).encode('utf-8')
                    code, content_type = 200, 'application/json; charset=utf-8'
                elif path == '/api/block-targets' and state.get('block_frame'):
                    body = json.dumps(state['block_frame'], allow_nan=False).encode('utf-8')
                    code, content_type = 200, 'application/json; charset=utf-8'
                elif path == '/frame.jpg' and state['ok']:
                    body, code, content_type = jpeg, 200, 'image/jpeg'
                else:
                    body, code, content_type = b'Frame unavailable', 503 if path=='/frame.jpg' else 404, 'text/plain'
                try:
                    self.send_response(code)
                    self.send_header('Content-Type', content_type)
                    self.send_header('Content-Length', str(len(body)))
                    self.send_header('Cache-Control', 'no-store')
                    self.end_headers()
                    self.wfile.write(body)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass

            def log_message(self, *args):
                pass

        self.server = ThreadingHTTPServer((config['host'], config['port']), Handler)
        self.server.daemon_threads = True
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)

    def snapshot(self):
        # Lock order follows capture -> result, so capture faults invalidate old detections.
        with self.camera.condition, self.lock:
            error = self.camera.error or self.error
            if self.result is None:
                return {'ok': False, 'error': error or '等待相机与模型'}, None
            age = time.monotonic()-self.result['timestamp_s']
            if error or age > self.config['stale_s']:
                return {'ok': False, 'error': error or '画面过期', 'age_s': age, 'targets': []}, None
            state = dict(self.result, ok=True, age_s=age)
            block = state.get('block_frame')
            if block and 'bridge' in block and time.monotonic() >= block['bridge']['until']:
                state['block_frame'] = dict(block, binding='expired')
                del state['block_frame']['bridge']
            return state, self.jpeg


def main():
    import cv2
    import numpy as np
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=Path('config/car_vision.json'))
    parser.add_argument('--camera', type=int)
    parser.add_argument('--port', type=int)
    parser.add_argument('--image', type=Path, help='离线图片检查，不打开相机或网页')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--block-fusion', action='store_true', help='同帧识别 AprilTag，供推块短时续跟')
    args = parser.parse_args()
    config = json.loads(args.config.read_text(encoding='utf-8-sig'))
    for name in ('camera', 'port'):
        if getattr(args, name) is not None:
            config[name] = getattr(args, name)
    cv2.setNumThreads(1)
    preprocess = FramePreprocessor(config['preprocessing'])
    detector = CarDetector(config['model'], config['confidence'], config['cpu_threads'],
                           include_blocks=config.get('include_blocks', False))
    bridge = None
    if args.block_fusion:
        from .block_bridge import BlockBridge
        if not detector.include_blocks or 'block' not in detector.names.values():
            raise ValueError('融合模式需要启用双类模型和 include_blocks')
        options = json.loads(Path('config/block_bridge.json').read_text(encoding='utf-8-sig'))
        bridge = BlockBridge(options, preprocess.config['output_calibration'], Path('config/vision.json'))
    if args.image:
        image = cv2.imdecode(np.fromfile(str(args.image), dtype=np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError('无法读取输入图片')
        frame = preprocess(image)
        targets, elapsed = detector.detect(frame)
        block = bridge.detect(frame, targets, time.monotonic()) if bridge else None
        if args.output:
            ok, encoded = cv2.imencode(args.output.suffix, annotate(frame, targets))
            if not ok:
                raise OSError('无法编码输出图片')
            encoded.tofile(str(args.output))
        print(json.dumps({'targets': [t for t in targets if t['class_name'] == 'car'],
                          'detections': targets, 'inference_ms': elapsed, 'block_frame': block,
                          'image_size': [frame.shape[1], frame.shape[0]]}), flush=True)
        return
    stopping = threading.Event()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *unused: stopping.set())
    camera = Camera(config, preprocess, stopping)
    preview = Preview(config, camera)
    preview.thread.start()
    camera.thread.start()
    sequence, processed = 0, 0
    times = deque(maxlen=30)
    print('Car preview http://{}:{}; CPU ONNX; no motor control'.format(config['host'], config['port']), flush=True)
    try:
        while not stopping.is_set():
            captured = camera.wait(sequence)
            if captured is None:
                continue
            sequence, timestamp, image, capture_fps = captured
            frame = preprocess(image)
            targets, elapsed = detector.detect(frame)
            block = bridge.detect(frame, targets, timestamp) if bridge else None
            ok, jpeg = cv2.imencode('.jpg', annotate(frame, targets), [cv2.IMWRITE_JPEG_QUALITY, 80])
            if not ok:
                raise RuntimeError('预览图像编码失败')
            times.append(time.monotonic())
            fps = (len(times)-1)/(times[-1]-times[0]) if len(times)>1 and times[-1]>times[0] else 0.
            with camera.condition, preview.lock:
                if camera.error or stopping.is_set():
                    break
                preview.result = {'sequence': sequence, 'timestamp_s': timestamp, 'capture_fps': capture_fps,
                                  'detect_fps': fps, 'inference_ms': elapsed,
                                  'targets': [t for t in targets if t['class_name'] == 'car'],
                                  'detections': targets,
                                  'block_frame': block,
                                  'image_size': [frame.shape[1], frame.shape[0]]}
                preview.jpeg = jpeg.tobytes()
            processed += 1
            if processed % 30 == 0:
                print('detect {:.1f} fps; inference {:.0f} ms; {} target(s)'.format(fps, elapsed, len(targets)), flush=True)
    finally:
        stopping.set()
        camera.thread.join(timeout=3)
        preview.server.shutdown()
        preview.server.server_close()


if __name__ == '__main__':
    main()
