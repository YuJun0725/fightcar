"""录像的只读网页预览；只转发已有MJPEG，不打开相机或调用识别。"""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import threading
import time


PAGE = '''<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>FightCar 录像预览</title><style>
body{font:18px sans-serif;max-width:960px;margin:24px auto;padding:0 16px;color:#222}
img{width:100%;background:#eee;min-height:200px}p{line-height:1.6}.note{font-size:15px;color:#666}
</style><h2>FightCar · 录像实时预览</h2><p id="status">等待相机画面……</p>
<img id="camera" alt="等待画面"><p class="note">此页面只用于取景。
预览刷新率不代表录像帧率；原始录像保存到鲁班猫。停止录制请在录像终端按 Ctrl+C。</p>
<script>
let previous=''; const image=document.getElementById('camera'), status=document.getElementById('status');
async function update(){
 if(!document.hidden){try{
  const response=await fetch('/frame.jpg?t='+Date.now(),{cache:'no-store'});
  if(!response.ok)throw Error('等待图像');
  const current=URL.createObjectURL(await response.blob());image.src=current;image.style.opacity=1;
  if(previous)URL.revokeObjectURL(previous);previous=current;
  status.textContent='实时画面 · 已接收第 '+response.headers.get('X-Frame-Sequence')+' 帧';
 }catch(e){status.textContent='等待画面或连接中断，请查看录像终端';image.style.opacity=.5;}}
 setTimeout(update,__INTERVAL__);
} update();</script></html>'''


class RecordingPreview:
    def __init__(self, host='0.0.0.0', port=8083, fps=5):
        self.lock = threading.Lock()
        self.jpeg = None
        self.sequence = 0
        self.timestamp = 0.
        self.error = None
        self.ended = False
        self.reader = None
        preview = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                path = self.path.split('?', 1)[0]
                if path == '/':
                    body = PAGE.replace('__INTERVAL__', str(round(1000 / fps))).encode('utf-8')
                    content_type, code, sequence = 'text/html; charset=utf-8', 200, None
                elif path == '/frame.jpg':
                    with preview.lock:
                        body, sequence = preview.jpeg, preview.sequence
                        stale = preview.ended or time.monotonic() - preview.timestamp > 2
                    code, content_type = 200, 'image/jpeg'
                    if body is None or stale:
                        code, content_type, body = 503, 'text/plain', b'Camera frame unavailable'
                else:
                    code, content_type, body, sequence = 404, 'text/plain', b'Not found', None
                try:
                    self.send_response(code)
                    self.send_header('Content-Type', content_type)
                    self.send_header('Content-Length', str(len(body)))
                    self.send_header('Cache-Control', 'no-store')
                    if sequence is not None:
                        self.send_header('X-Frame-Sequence', str(sequence))
                    self.end_headers()
                    self.wfile.write(body)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass  # 浏览器离开或网络变慢不影响相机管道。

            def log_message(self, *args):
                pass

        self.server = ThreadingHTTPServer((host, port), Handler)
        self.server.daemon_threads = True
        self.http = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.http.start()

    @property
    def address(self):
        return self.server.server_address

    def start_stream(self, stream):
        self.reader = threading.Thread(target=self._read, args=(stream,), daemon=True)
        self.reader.start()

    def _read(self, stream):
        try:
            while True:
                row = stream.readline(1024)
                if not row:
                    break
                if not row.startswith(b'--'):
                    continue
                if row.rstrip().endswith(b'--'):
                    break
                length = None
                for _ in range(32):
                    row = stream.readline(1024)
                    if not row:
                        return  # FFmpeg正常结束时可能留下最后一个边界行。
                    if row in (b'\r\n', b'\n'):
                        break
                    if row.lower().startswith(b'content-length:'):
                        length = int(row.split(b':', 1)[1])
                if length is None or not 0 < length <= 32 * 1024 * 1024:
                    raise ValueError('预览JPEG长度无效')
                jpeg = stream.read(length)
                if len(jpeg) != length:
                    break  # 停止时舍弃尚未写完的预览帧，录像成功与否由录制器判断。
                with self.lock:
                    self.jpeg = jpeg
                    self.sequence += 1
                    self.timestamp = time.monotonic()
        except Exception as error:
            self.error = str(error)
            # 预览解析异常后仍持续排空管道，不能让录像等待预览。
            try:
                while stream.read(65536):
                    pass
            except OSError:
                pass
        finally:
            with self.lock:
                self.ended = True
            stream.close()

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.http.join(timeout=2)
        if self.reader:
            self.reader.join(timeout=2)
