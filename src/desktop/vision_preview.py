"""本机摄像头实时预览与 AprilTag 测试；不连接开发板、不控制电机。"""

import argparse
from dataclasses import dataclass, field
from pathlib import Path
import queue
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk

SRC = Path(__file__).resolve().parents[1]
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from fightcar.vision.config import load_config


@dataclass
class PreviewFrame:
    image: object
    detections: list
    fps: float
    processing_ms: float
    data: object = None
    received_at: float = 0.0
    positions: list = field(default_factory=list)
    warnings: tuple = ()


class CameraWorker(threading.Thread):
    """唯一相机所有者；队列只保留最新帧，工作线程不调用 Tk。"""

    def __init__(self, config, source, detect_tags=True, processor=None):
        super().__init__(daemon=True)
        self.config = config
        self.source = source
        self.detect_tags = detect_tags
        self.processor = processor
        self.stop_event = threading.Event()
        self.frames = queue.Queue(maxsize=1)
        self.error = None

    def run(self):
        capture = None
        try:
            from fightcar.vision.apriltag import annotate_frame, cv2

            cv2.setNumThreads(self.config["detector"]["opencv_threads"])
            pipeline = None
            if self.detect_tags and self.processor is None:
                from fightcar.vision.pipeline import VisionPipeline
                pipeline = VisionPipeline(self.config)
            capture = cv2.VideoCapture(self.source)
            if not capture.isOpened():
                raise RuntimeError("无法打开摄像头，请检查编号、连接和相机权限，并关闭占用它的软件")
            camera = self.config["camera"]
            capture.set(cv2.CAP_PROP_FRAME_WIDTH, camera["width"])
            capture.set(cv2.CAP_PROP_FRAME_HEIGHT, camera["height"])
            capture.set(cv2.CAP_PROP_FPS, camera["fps"])
            capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            interval_start = time.monotonic()
            count, fps = 0, 0.0
            while not self.stop_event.is_set():
                success, frame = capture.read()
                if self.stop_event.is_set():
                    break
                if not success or frame is None:
                    raise RuntimeError("摄像头读取失败，请检查连接或更换摄像头编号")
                started = time.monotonic()
                detections, positions, warnings, data = [], [], (), None
                if self.processor is not None:
                    image, data = self.processor(frame)
                else:
                    if pipeline is not None:
                        result = pipeline.detect(frame, timestamp_s=started)
                        detections, positions, warnings = result.detections, result.positions, result.warnings
                    # 检测用原始分辨率；后续界面缩放不参与位姿计算。
                    image = annotate_frame(frame, detections) if pipeline is not None else frame
                now = time.monotonic()
                count += 1
                if now - interval_start >= 0.5:
                    fps = count / (now - interval_start)
                    count, interval_start = 0, now
                packet = PreviewFrame(image, detections, fps, (now - started) * 1000, data, started,
                                      positions=positions, warnings=warnings)
                try:
                    self.frames.get_nowait()
                except queue.Empty:
                    pass
                self.frames.put_nowait(packet)
        except Exception as error:
            self.error = str(error)
        finally:
            if capture is not None:
                capture.release()


def describe_detections(detections):
    if not detections:
        return "本帧未检测到 AprilTag"
    reasons = {
        "calibration_missing": "未标定，仅像素位置",
        "tag_size_missing": "未填写标签黑框边长，仅像素位置",
        "pose_rejected": "本帧位姿未通过检查",
    }
    lines = []
    for item in detections:
        line = "ID {}  像素中心 ({:.1f}, {:.1f})".format(item.tag_id, *item.center_px)
        if item.pose is None:
            line += "  | " + reasons.get(item.pose_status, item.pose_status)
        else:
            line += "  | 标签 XYZ=({:.3f}, {:.3f}, {:.3f}) m".format(*item.pose.tag_position_m)
            if item.pose.block_position_m is not None:
                line += "\n    方块中心 XYZ=({:.3f}, {:.3f}, {:.3f}) m".format(*item.pose.block_position_m)
            else:
                line += "\n    方块中心偏移未配置"
        lines.append(line)
    return "\n".join(lines)


def describe_positions(positions, warnings=()):
    """与原始标签观测分开展示，避免把滤波值误认为本帧原始测量。"""
    sources = {"tag": "单标签", "single_tag": "单面估计",
               "multi_tag_fusion": "多标签融合", "same_id_fusion": "同 ID 多面融合"}
    methods = {"none": "关闭", "ema": "指数平滑", "mean": "滑动平均", "median": "中值"}
    lines = []
    for item in positions:
        label = "方块中心" if item.kind == "block" else "标签中心"
        lines.append("{} {} | {} | {}个标签 {} | 滤波：{}".format(
            item.target_id, label, sources.get(item.source, item.source), len(item.tag_ids),
            ",".join(str(tag_id) for tag_id in item.tag_ids), methods.get(item.filter_method, item.filter_method)))
        lines.append("    滤波前 XYZ=({:.3f}, {:.3f}, {:.3f}) m".format(*item.raw_position_m))
        lines.append("    输出 XYZ=({:.3f}, {:.3f}, {:.3f}) m".format(*item.position_m))
        if item.rejected_tag_ids:
            lines.append("    未参与融合的标签：" + ",".join(str(tag_id) for tag_id in item.rejected_tag_ids))
    lines.extend("提示：" + warning for warning in warnings)
    return "\n".join(lines)


class PreviewApp:
    def __init__(self, root, config, source=None):
        self.root = root
        self.config = config
        self.worker = None
        self.photo = None
        self.closing_at = None
        root.title("FightCar 摄像头与 AprilTag 测试")
        root.minsize(700, 560)
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.bind("<Escape>", lambda event: self.close())
        self.source = tk.StringVar(value=str(config["camera"]["source"] if source is None else source))
        self.detect_tags = tk.BooleanVar(value=True)
        self.status = tk.StringVar(value="连接电脑上的摄像头，选择编号后点击“开始”。无需连接鲁班猫。")
        self.metrics = tk.StringVar(value="")

        controls = ttk.Frame(root, padding=10)
        controls.pack(fill="x")
        ttk.Label(controls, text="摄像头编号：").pack(side="left")
        self.source_entry = ttk.Entry(controls, textvariable=self.source, width=10)
        self.source_entry.pack(side="left", padx=(0, 12))
        self.detect_check = ttk.Checkbutton(controls, text="识别 AprilTag", variable=self.detect_tags)
        self.detect_check.pack(side="left", padx=(0, 12))
        self.start_button = ttk.Button(controls, text="开始", command=self.start)
        self.start_button.pack(side="left", padx=4)
        self.stop_button = ttk.Button(controls, text="停止", command=self.stop, state="disabled")
        self.stop_button.pack(side="left", padx=4)

        self.preview = tk.Label(root, text="等待打开摄像头", bg="#202020", fg="white")
        self.preview.pack(fill="both", expand=True, padx=10)
        ttk.Label(root, textvariable=self.metrics, padding=(10, 5)).pack(anchor="w")
        self.results = tk.Text(root, height=8, wrap="word", state="disabled")
        self.results.pack(fill="x", padx=10)
        ttk.Label(root, textvariable=self.status, wraplength=850, padding=10).pack(anchor="w")
        self._poll()

    def _set_results(self, text):
        self.results.configure(state="normal")
        self.results.delete("1.0", "end")
        self.results.insert("1.0", text)
        self.results.configure(state="disabled")

    def _clear_frame(self, text):
        self.photo = None
        self.preview.configure(image="", text=text)
        self.metrics.set("")
        self._set_results("")

    def start(self):
        if self.worker is not None or self.closing_at is not None:
            return
        value = self.source.get().strip()
        if not value:
            self.status.set("请填写摄像头编号，例如 0 或 1。")
            return
        source = int(value) if value.isdecimal() else value
        self._clear_frame("正在打开摄像头…")
        self.worker = CameraWorker(self.config, source, self.detect_tags.get())
        self.start_button.configure(state="disabled")
        self.source_entry.configure(state="disabled")
        self.detect_check.configure(state="disabled")
        self.stop_button.configure(state="normal")
        self.status.set("正在打开摄像头…")
        self.worker.start()

    def stop(self):
        if self.worker is not None:
            self.worker.stop_event.set()
            self.stop_button.configure(state="disabled")
            self._clear_frame("等待释放摄像头…")
            self.status.set("正在停止；设备释放后可以重新开始。")

    def close(self):
        if self.closing_at is None:
            self.closing_at = time.monotonic()
            self.stop()

    def _show_frame(self, packet):
        from fightcar.vision.apriltag import cv2

        image = packet.image
        height, width = image.shape[:2]
        available_width = max(1, self.preview.winfo_width())
        available_height = max(1, self.preview.winfo_height())
        scale = min(available_width / width, available_height / height, 1.0)
        if scale < 1:
            image = cv2.resize(image, (max(1, int(width * scale)), max(1, int(height * scale))))
        rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        header = "P6\n{} {}\n255\n".format(rgb.shape[1], rgb.shape[0]).encode("ascii")
        self.photo = tk.PhotoImage(data=header + rgb.tobytes(), format="PPM")
        self.preview.configure(image=self.photo, text="")
        self.metrics.set("原始画面 {}×{}  |  采集处理 {:.1f} FPS  |  检测绘制 {:.1f} ms".format(
            width, height, packet.fps, packet.processing_ms))
        if self.detect_tags.get():
            text = describe_detections(packet.detections)
            positions = describe_positions(packet.positions, packet.warnings)
            if positions:
                text += "\n\n位置处理结果：\n" + positions
            self._set_results(text)
        else:
            self._set_results("仅预览，未启用识别")
        if not self.detect_tags.get():
            status = "实时预览中。点击停止或按 Esc 退出。"
        elif self.config["camera"]["calibration"] is None:
            status = "实时预览中；未标定，仅识别 ID 和像素位置。标签类型：" + self.config["family"]
        elif self.config["tag_size_m"] is None:
            status = "实时预览中；未填写标签黑框边长，仅输出 ID 和像素位置。"
        else:
            status = "相机坐标：X 向右、Y 向下、Z 向前；单位米。请使用本摄像头的标定参数。"
        self.status.set(status)

    def _poll(self):
        worker = self.worker
        if worker is not None:
            if not worker.stop_event.is_set() and self.closing_at is None:
                try:
                    packet = worker.frames.get_nowait()
                except queue.Empty:
                    pass
                else:
                    try:
                        self._show_frame(packet)
                    except Exception as error:
                        self.stop()
                        worker.error = "显示失败：" + str(error)
            if not worker.is_alive():
                error = worker.error
                self.worker = None
                self._clear_frame("摄像头已停止")
                self.start_button.configure(state="normal")
                self.source_entry.configure(state="normal")
                self.detect_check.configure(state="normal")
                self.stop_button.configure(state="disabled")
                self.status.set(error or "摄像头已释放，可以重新开始。")
        if self.closing_at is not None:
            if self.worker is None or time.monotonic() - self.closing_at >= 2.0:
                if self.worker is not None:
                    print("相机驱动仍阻塞，窗口退出；进程结束后由系统回收设备。", file=sys.stderr)
                self.root.destroy()
                return
        self.root.after(30, self._poll)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", help="初始相机编号，默认读 vision.json，可在窗口中修改")
    parser.add_argument("--config", type=Path, help="默认读取项目 config/vision.json")
    args = parser.parse_args(argv)
    try:
        config = load_config(args.config)
    except Exception as error:
        print("视觉配置错误：" + str(error), file=sys.stderr)
        return 1
    try:
        from fightcar.vision.apriltag import cv2  # 在用户开始之前给出依赖错误。
    except ImportError as error:
        print("预览启动失败：{}\n请先安装 src/fightcar/vision/requirements.txt 中的依赖。".format(error), file=sys.stderr)
        return 1
    root = tk.Tk()
    app = PreviewApp(root, config, args.camera)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        app.close()
        root.mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
