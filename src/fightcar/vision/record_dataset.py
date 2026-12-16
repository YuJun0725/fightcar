"""独立 USB 相机录像；Python 3.8+ 标准库和系统 FFmpeg，不加载识别或电机。"""
import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import shlex
import shutil
import signal
import subprocess
import sys
import uuid


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description='采集不带标注的原始相机视频，供抽帧训练')
    parser.add_argument('--camera', default='0', help='摄像头编号或 /dev/video0、/dev/v4l/by-id/...')
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    parser.add_argument('--fps', type=int, default=30, help='请求采集帧率，实际模式由驱动决定')
    parser.add_argument('--seconds', type=float, default=0, help='录制秒数；0 表示直到 Ctrl+C')
    parser.add_argument('--output-dir', type=Path, default=Path('recordings/dataset'))
    parser.add_argument('--input-format', choices=('mjpeg', 'yuyv422'), default='mjpeg',
                        help='默认直接保存相机 MJPEG；YUYV 模式会重新编码为 MJPEG')
    exposure = parser.add_mutually_exclusive_group()
    exposure.add_argument('--exposure', type=int, help='手动曝光，单位100微秒；示例40=4毫秒，数值越小越暗')
    exposure.add_argument('--auto-exposure', action='store_true', help='恢复当前UVC相机的自动曝光模式3')
    parser.add_argument('--set-exposure-only', action='store_true', help='只设置并读回曝光，不录像')
    parser.add_argument('--preview', action='store_true', help='同时提供浏览器实时预览（仅MJPEG）')
    parser.add_argument('--preview-host', default='0.0.0.0')
    parser.add_argument('--preview-port', type=int, default=8083)
    parser.add_argument('--preview-fps', type=int, default=5, help='网页刷新帧率，1~15，默认5；不改变录像帧率')
    parser.add_argument('--list-formats', action='store_true', help='只列出设备支持的模式，不录像')
    parser.add_argument('--dry-run', action='store_true', help='只显示命令，不打开设备或创建文件')
    args = parser.parse_args(argv)
    if min(args.width, args.height, args.fps) <= 0:
        parser.error('宽、高和帧率必须大于零')
    if not math.isfinite(args.seconds) or args.seconds < 0:
        parser.error('录制时长必须是非负有限数')
    if args.exposure is not None and args.exposure <= 0:
        parser.error('曝光值必须大于零')
    has_exposure = args.exposure is not None or args.auto_exposure
    if args.set_exposure_only and not has_exposure:
        parser.error('--set-exposure-only 需要搭配 --exposure 或 --auto-exposure')
    if args.list_formats and has_exposure:
        parser.error('列举相机格式时不设置曝光，请分两次运行')
    if not 1 <= args.preview_port <= 65535 or not 1 <= args.preview_fps <= 15:
        parser.error('预览端口须为1~65535，刷新帧率须为1~15')
    if args.preview and (args.input_format != 'mjpeg' or args.set_exposure_only or args.list_formats):
        parser.error('--preview 仅用于MJPEG录像，不能搭配只调曝光或只列格式')
    if args.camera.isdecimal():
        args.camera = '/dev/video' + args.camera
    if not args.camera.startswith('/dev/'):
        parser.error('此工具用于 Linux 相机，请指定编号或 /dev/ 下的设备路径')
    return args


def exposure_commands(args, executable='v4l2-ctl'):
    base = [executable, '-d', args.camera]
    if args.exposure is not None:
        return [base + ['--set-ctrl=exposure_auto=1'],
                base + ['--set-ctrl=exposure_absolute=' + str(args.exposure)]]
    if args.auto_exposure:
        return [base + ['--set-ctrl=exposure_auto=3']]
    return []


def configure_exposure(args):
    """适配当前UVC相机；读回验证，失败时尽力恢复设置前的曝光。"""
    if args.exposure is None and not args.auto_exposure:
        return None
    executable = shutil.which('v4l2-ctl')
    if executable is None:
        raise RuntimeError('设置曝光需要 v4l2-ctl，请先安装：sudo apt install v4l-utils')
    base = [executable, '-d', args.camera]

    def run(command):
        result = subprocess.run(command, capture_output=True, text=True, encoding='utf-8', timeout=5)
        if result.returncode:
            raise RuntimeError((result.stderr or result.stdout).strip() or '相机曝光设置失败')
        return result.stdout

    def read():
        output = run(base + ['--get-ctrl=exposure_auto,exposure_absolute'])
        values = {}
        for row in output.splitlines():
            key, separator, value = row.strip().partition(':')
            if separator and key in ('exposure_auto', 'exposure_absolute'):
                values[key] = int(value.strip())
        if len(values) != 2:
            raise RuntimeError('相机未返回完整的曝光参数')
        return values

    before = read()
    try:
        for command in exposure_commands(args, executable):
            run(command)
        after = read()
        expected_mode = 1 if args.exposure is not None else 3
        if after['exposure_auto'] != expected_mode or (
                args.exposure is not None and after['exposure_absolute'] != args.exposure):
            raise RuntimeError('曝光读回值与请求不同：' + str(after))
    except Exception as error:
        try:
            run(base + ['--set-ctrl=exposure_auto=1'])
            run(base + ['--set-ctrl=exposure_absolute=' + str(before['exposure_absolute'])])
            run(base + ['--set-ctrl=exposure_auto=' + str(before['exposure_auto'])])
            if read() != before:
                raise RuntimeError('恢复后的曝光读回值不一致')
        except Exception as restore_error:
            raise RuntimeError('{}；恢复原曝光也失败：{}'.format(error, restore_error)) from error
        raise RuntimeError('{}；已恢复原曝光设置'.format(error)) from error
    return dict(before=before, after=after, exposure_unit_us=100)


def build_command(args, output, ffmpeg='ffmpeg'):
    command = [ffmpeg, '-hide_banner', '-nostdin', '-n', '-f', 'v4l2']
    if args.list_formats:
        return command + ['-list_formats', 'all', '-i', args.camera]
    command += ['-input_format', args.input_format,
                '-video_size', '{}x{}'.format(args.width, args.height),
                '-framerate', str(args.fps), '-i', args.camera, '-map', '0:v:0', '-an']
    if args.seconds:
        command += ['-t', str(args.seconds)]
    if args.input_format == 'mjpeg':
        command += ['-c:v', 'copy']  # 保留相机原生压缩，不解码、缩放、去畸变或画框。
    else:
        command += ['-c:v', 'mjpeg', '-q:v', '2', '-pix_fmt', 'yuvj422p', '-threads', '2', '-vsync', '0']
    command += ['-f', 'avi', str(output)]
    if args.preview:
        command += ['-map', '0:v:0', '-an']
        if args.seconds:
            command += ['-t', str(args.seconds)]
        # 第二路仅复制JPEG，独立FIFO满时丢预览帧，绝不向录像分支丢帧。
        command += ['-c:v', 'copy', '-f', 'fifo', '-fifo_format', 'mpjpeg',
                    '-queue_size', '2', '-drop_pkts_on_overflow', '1', 'pipe:1']
    return command


def inspect_video(output, ffprobe='ffprobe'):
    command = [ffprobe, '-v', 'error', '-select_streams', 'v:0',
               '-read_intervals', '%+#1', '-show_frames', '-show_streams', '-show_format',
               '-show_entries', 'frame=width,height:stream=codec_name,width,height,avg_frame_rate,r_frame_rate,nb_frames:format=duration,size',
               '-of', 'json', str(output)]
    result = subprocess.run(command, check=True, capture_output=True, text=True,
                            encoding='utf-8', timeout=15)
    details = json.loads(result.stdout)
    if not details.get('frames'):
        raise RuntimeError('录像没有可解码图像，不能视为录制成功')
    return details


def record(command, output, info, ffprobe='ffprobe', preview=None):
    """中断后先让 FFmpeg 写完容器，再验证；失败保留文件及失败记录。"""
    child = None
    previous = {}
    info.update(status='recording', command=command)
    sidecar = output.with_suffix('.json')
    # 独占创建同名记录；FFmpeg -n 另外保证视频永不覆盖旧文件。
    with sidecar.open('x', encoding='utf-8') as stream:
        json.dump(info, stream, ensure_ascii=False, indent=2)

    def interrupt(signum, frame):
        raise KeyboardInterrupt

    try:
        for name in ('SIGINT', 'SIGTERM', 'SIGHUP'):
            sig = getattr(signal, name, None)
            if sig is not None:
                previous[sig] = signal.signal(sig, interrupt)
        child = subprocess.Popen(command, stdin=subprocess.DEVNULL, start_new_session=True,
                                 stdout=subprocess.PIPE if preview is not None else None)
        if preview is not None:
            preview.start_stream(child.stdout)
        stopped = False
        try:
            code = child.wait()
        except KeyboardInterrupt:
            stopped = True
            print('\n正在保存录像，请稍候……', flush=True)
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
            code = child.wait(timeout=15)
        info['ffmpeg_returncode'] = code
        if code != 0 and not (stopped and code == 255):
            raise RuntimeError('FFmpeg 退出码 {}，请查看上方错误；部分录像已保留'.format(code))
        info['video'] = inspect_video(output, ffprobe)
        seconds = info.get('requested', {}).get('seconds')
        if not stopped and seconds == 0:
            raise RuntimeError('持续录像意外结束，可能相机断流；部分视频已保留')
        if not stopped and seconds:
            duration = float(info['video'].get('format', {}).get('duration', 0))
            if duration < seconds - 0.5:
                raise RuntimeError('录像提前结束：请求 {} 秒，视频仅 {:.2f} 秒'.format(seconds, duration))
        info.update(status='saved', stopped_by_user=stopped)
        return info
    except BaseException as error:
        info.update(status='failed', error='{}: {}'.format(type(error).__name__, error))
        raise
    finally:
        try:
            if child is not None and child.poll() is None:
                child.kill()
                child.wait(timeout=5)
        finally:
            for sig, handler in previous.items():
                signal.signal(sig, handler)
            if preview is not None:
                info['preview'] = dict(received_frames=preview.sequence, error=preview.error)
            info['finished_at'] = datetime.now().astimezone().isoformat()
            sidecar.write_text(json.dumps(info, ensure_ascii=False, indent=2), encoding='utf-8')


def main(argv=None):
    args = parse_args(argv)
    stamp = datetime.now().astimezone()
    output = args.output_dir.expanduser().resolve() / (
        'camera_{}_{}.avi'.format(stamp.strftime('%Y%m%d_%H%M%S_%f'), uuid.uuid4().hex[:6]))
    command = build_command(args, output)
    if args.dry_run:
        for setting in exposure_commands(args):
            print(' '.join(shlex.quote(part) for part in setting))
        if not args.set_exposure_only:
            print(' '.join(shlex.quote(part) for part in command))
        return 0
    preview = None
    try:
        if not sys.platform.startswith('linux'):
            raise RuntimeError('请在鲁班猫 Ubuntu 上运行；电脑离线查看命令可加 --dry-run')
        if not Path(args.camera).exists():
            raise RuntimeError('找不到相机设备：' + args.camera)
        if args.set_exposure_only:
            controls = configure_exposure(args)
            print('曝光设置已读回验证：' + json.dumps(controls['after'], ensure_ascii=False))
            return 0
        if not shutil.which('ffmpeg') or (not args.list_formats and not shutil.which('ffprobe')):
            raise RuntimeError('缺少 FFmpeg，请先运行：sudo apt install ffmpeg')
        if args.list_formats:
            # FFmpeg 列举模式后通常以 1 退出；设备错误也直接显示，不假称成功。
            return subprocess.call(command, stdin=subprocess.DEVNULL)
        if args.preview:
            from .record_preview import RecordingPreview
            preview = RecordingPreview(args.preview_host, args.preview_port, args.preview_fps)
            print('实时浏览：电脑打开 http://开发板IP:{} （Ctrl+C结束录像和预览）'.format(
                args.preview_port), flush=True)
        controls = configure_exposure(args)
        if controls:
            print('本次曝光（已读回验证）：' + json.dumps(controls['after'], ensure_ascii=False), flush=True)
        output.parent.mkdir(parents=True, exist_ok=True)
        print('启动录像：{}\n请求 {}x{} / {} FPS；Ctrl+C 保存结束。'.format(
            output, args.width, args.height, args.fps), flush=True)
        record(command, output, dict(started_at=stamp.isoformat(), camera=args.camera,
               requested=dict(width=args.width, height=args.height, fps=args.fps,
                              seconds=args.seconds, input_format=args.input_format,
                              exposure=args.exposure, auto_exposure=args.auto_exposure,
                              preview=args.preview),
               camera_controls=controls,
               image_processing='none'), ffprobe='ffprobe', preview=preview)
        print('[SAVED] {}\n首帧解码通过；实际视频参数保存在 {}'.format(output, output.with_suffix('.json')))
        return 0
    except (OSError, RuntimeError, subprocess.SubprocessError, ValueError) as error:
        print('录像未完成：{}\n若相机忙，请先退出 web_preview 或其他占用相机的程序。'.format(error), file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print('录像收尾被再次中断，请检查视频和同名 JSON 记录。', file=sys.stderr)
        return 130
    finally:
        if preview is not None:
            preview.close()


if __name__ == '__main__':
    raise SystemExit(main())
