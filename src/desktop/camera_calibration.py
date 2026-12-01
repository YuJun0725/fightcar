"""棋盘格相机标定窗口：采集原图、计算内参/畸变、备份并写入视觉配置。"""

import argparse
from copy import deepcopy
from datetime import datetime
from pathlib import Path
import queue
import sys
import threading
import time
import tkinter as tk
from tkinter import filedialog, ttk

SRC = Path(__file__).resolve().parents[1]
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from desktop.vision_preview import CameraWorker
from fightcar.vision.config import default_path, load_config


class CalibrationApp:
    def __init__(self, root, config_path, output_dir=None):
        self.root = root
        self.config_path = Path(config_path).resolve()
        self.config = load_config(self.config_path)
        self.output_dir = Path(output_dir) if output_dir else SRC.parent / "measurements" / "camera_calibration"
        self.worker = None
        self.job = None
        self.job_results = queue.Queue(maxsize=1)
        self.latest = None
        self.photo = None
        self.samples = []
        self.session_dir = None
        self.sequence = 0
        self.board = None
        self.camera_source = None
        self.result = None
        self.result_path = None
        self.closing_at = None
        self.status = tk.StringVar(value="先准备平整棋盘格，填写内角点数和实测方格边长，再开始预览。")
        self.count = tk.StringVar(value="已采集 0 张；至少10张，建议15～25张不同倾角和位置。")
        self.frame_info = tk.StringVar(value="")
        camera = self.config["camera"]
        self.values = {key: tk.StringVar(value=str(value)) for key, value in {
            "source": camera["source"], "width": camera["width"], "height": camera["height"],
            "cols": 9, "rows": 6, "square": 20.0,
        }.items()}
        root.title("FightCar 相机标定")
        root.geometry("940x820")
        root.minsize(800, 700)
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.bind("<Escape>", lambda event: self.close())
        root.bind("<space>", self.capture_key)
        fields = ttk.Frame(root, padding=10)
        fields.pack(fill="x")
        self.entries = []
        for index, (key, label) in enumerate([
            ("source", "相机编号"), ("width", "宽像素"), ("height", "高像素"),
            ("cols", "内角点列"), ("rows", "内角点行"), ("square", "方格边长mm"),
        ]):
            ttk.Label(fields, text=label).grid(row=0, column=index, padx=5)
            entry = ttk.Entry(fields, textvariable=self.values[key], width=12)
            entry.grid(row=1, column=index, padx=5)
            self.entries.append(entry)
        ttk.Label(root, text="默认9×6内角点对应10×7个方格；20mm是示例值，请量实际打印的单个方格。",
                  padding=(10, 0)).pack(anchor="w")
        controls = ttk.Frame(root, padding=10)
        controls.pack(fill="x")
        self.buttons = {}
        for key, label, command in [
            ("board", "导出棋盘格", self.export_board), ("start", "开始预览", self.start),
            ("stop", "停止", self.stop), ("capture", "采集当前帧", self.capture),
            ("undo", "撤销上一张", self.undo), ("clear", "清空样本", self.clear),
            ("calculate", "计算标定", self.calculate), ("apply", "写入视觉配置", self.apply),
        ]:
            button = ttk.Button(controls, text=label, command=command)
            button.pack(side="left", padx=2)
            self.buttons[key] = button
        count_row = ttk.Frame(root, padding=(10, 0))
        count_row.pack(fill="x")
        ttk.Label(count_row, textvariable=self.count).pack(side="left")
        photos = ttk.Button(count_row, text="用原图标定", command=self.calculate_photos)
        photos.pack(side="right")
        self.buttons["photos"] = photos
        ttk.Label(root, textvariable=self.frame_info, padding=(10, 0)).pack(anchor="w")
        self.preview = tk.Label(root, bg="#202020", fg="white", text="等待打开摄像头")
        self.preview.pack(fill="both", expand=True, padx=10, pady=8)
        self.report = tk.Text(root, height=8, wrap="word", state="disabled")
        self.report.pack(fill="x", padx=10)
        ttk.Label(root, textvariable=self.status, wraplength=900, padding=10).pack(anchor="w")
        self._update_controls()
        self._poll()

    def _board_from_fields(self):
        from desktop.calibration import BoardSpec
        board = BoardSpec(int(self.values["cols"].get()), int(self.values["rows"].get()),
                          float(self.values["square"].get()))
        board.validate()
        return board

    def _update_controls(self):
        running = self.worker is not None
        busy = self.job is not None
        stopped = running and self.worker.stop_event.is_set()
        enabled = {
            "board": not busy, "start": not running and not busy,
            "stop": running and not stopped, "capture": running and not stopped and not busy,
            "undo": bool(self.samples) and not busy, "clear": bool(self.samples) and not busy,
            "calculate": len(self.samples) >= 10 and not running and not busy,
            "apply": self.result is not None and not running and not busy,
            "photos": not self.samples and not running and not busy,
        }
        for key, button in self.buttons.items():
            button.configure(state="normal" if enabled[key] and self.closing_at is None else "disabled")
        for entry in self.entries:
            entry.configure(state="disabled" if running or busy or self.samples else "normal")
        self.count.set("已采集 {} 张；至少10张，建议15～25张不同倾角和位置。".format(len(self.samples)))

    def _set_report(self, text):
        self.report.configure(state="normal")
        self.report.delete("1.0", "end")
        self.report.insert("1.0", text)
        self.report.configure(state="disabled")

    def export_board(self):
        from desktop.calibration import make_board_svg
        try:
            board = self._board_from_fields()
            svg = make_board_svg(board)
            path = filedialog.asksaveasfilename(
                parent=self.root, title="保存可打印棋盘格", defaultextension=".svg",
                initialfile="checkerboard_{}x{}_{}mm.svg".format(board.cols, board.rows, board.square_size_mm),
                filetypes=[("SVG", "*.svg")])
            if path:
                Path(path).write_text(svg, encoding="utf-8")
                self.status.set("已保存棋盘格；按100%实际大小打印，贴平整硬板，再用尺子检查方格大小。")
        except Exception as error:
            self.status.set(str(error))

    def start(self):
        if self.worker is not None or self.job is not None or self.closing_at is not None:
            return
        try:
            from desktop.calibration import find_corners, cv2
            self.board = self._board_from_fields()
            config = deepcopy(self.config)
            for key in ("width", "height"):
                value = int(self.values[key].get())
                if value <= 0:
                    raise ValueError("画面宽高必须为正整数")
                config["camera"][key] = value
            source = self.values["source"].get().strip()
            if not source:
                raise ValueError("请填写相机编号")
            self.camera_source = int(source) if source.isdecimal() else source
            board = self.board

            def process(frame):
                corners = find_corners(frame, board)
                annotated = frame.copy()
                if corners is not None:
                    cv2.drawChessboardCorners(annotated, (board.cols, board.rows), corners, True)
                return annotated, (frame, corners)

            self.latest = None
            self.worker = CameraWorker(config, self.camera_source, detect_tags=False, processor=process)
            self.worker.start()
            self.status.set("正在打开相机；棋盘格需完整入镜。检测到角点后点击采集或按空格。")
            self._update_controls()
        except Exception as error:
            self.status.set("无法开始：" + str(error))

    def stop(self):
        if self.worker is not None:
            self.worker.stop_event.set()
            self.latest = None
            self.status.set("正在等待相机释放…")
            self._update_controls()

    def capture_key(self, event):
        if not isinstance(event.widget, (ttk.Entry, tk.Entry, tk.Text)):
            self.capture()
            return "break"

    def capture(self):
        if self.worker is None or self.worker.stop_event.is_set() or self.job is not None:
            return
        if self.latest is None or time.monotonic() - self.latest.received_at > 1.0:
            self.status.set("没有新鲜画面，请等待相机刷新后采集。")
            return
        frame, corners = self.latest.data
        if corners is None:
            self.status.set("没有检测到完整棋盘格，不能采集。检查内角点数、清晰度和遮挡。")
            return
        from desktop.calibration import cv2, np
        size = (frame.shape[1], frame.shape[0])
        if self.samples and size != self.samples[0]["size"]:
            self.status.set("画面大小变化，不能混入同一组；请停止并清空样本后重试。")
            return
        if any(min(np.sqrt(np.mean(np.sum((corners - item["corners"]) ** 2, axis=2))),
                   np.sqrt(np.mean(np.sum((corners[::-1] - item["corners"]) ** 2, axis=2)))) < 5.0
               for item in self.samples):
            self.status.set("与已有图片太相似，请移动棋盘格或改变倾角再采集。")
            return
        try:
            success, image = cv2.imencode(".png", frame)
            if not success:
                raise OSError("原图编码失败")
            if self.session_dir is None:
                self.session_dir = self.output_dir / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
                self.session_dir.mkdir(parents=True, exist_ok=False)
            self.sequence += 1
            path = self.session_dir / "sample_{:04d}.png".format(self.sequence)
            path.write_bytes(image.tobytes())
            self.samples.append({"corners": corners.copy(), "size": size, "file": path.name})
            self.result = None
            self._set_report("")
            self.status.set("已保存第{}张。接着拍左右/上下区域、近远距离及绕不同轴倾斜的姿态。".format(len(self.samples)))
            self._update_controls()
        except Exception as error:
            self.status.set("采集保存失败：" + str(error))

    def undo(self):
        if self.samples and self.job is None:
            self.samples.pop()
            self.result = None
            self._set_report("")
            self._update_controls()
            self.status.set("已从本次计算中移除上一张，原图保留。")

    def clear(self):
        if self.job is None:
            self.samples = []
            self.result = None
            self.session_dir = None
            self.sequence = 0
            self._set_report("")
            self._update_controls()
            self.status.set("已清空本次样本；以前保存的图片和结果保留。")

    def calculate(self):
        if self.worker is not None or self.job is not None:
            self.status.set("请先停止预览，等相机释放后计算。")
            return
        if len(self.samples) < 10:
            self.status.set("至少需要10张不同姿态的完整棋盘格图片。")
            return
        from desktop.calibration import calibrate_samples
        points = [item["corners"].copy() for item in self.samples]
        size, board = self.samples[0]["size"], self.board
        files = [item["file"] for item in self.samples]
        destination = self.session_dir / "calibration_result.json"

        def solve():
            result = calibrate_samples(points, size, board)
            result["sample_files"] = files
            return result

        self._start_calculation(solve, destination)

    def calculate_photos(self):
        if self.worker is not None or self.job is not None or self.samples or self.closing_at is not None:
            return
        from desktop.calibration import calibrate_photos
        try:
            board = self._board_from_fields()
            paths = filedialog.askopenfilenames(
                parent=self.root, title="选择同一相机、同一分辨率的棋盘格原图",
                filetypes=[("图像", "*.png *.jpg *.jpeg *.bmp")])
            if not paths:
                return
            folder = self.output_dir / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
            self.camera_source = None  # 原图不携带 PC 或板端的相机编号。
            self._start_calculation(lambda: calibrate_photos(paths, board), folder / "calibration_result.json")
        except Exception as error:
            self.status.set("原图标定无法启动：" + str(error))

    def _start_calculation(self, solve, destination):
        from desktop.calibration import save_result
        source = self.camera_source

        def compute():
            try:
                result = solve()
                if source is not None:
                    result["camera_source"] = source
                save_result(result, destination)
                self.job_results.put((result, destination, None))
            except Exception as error:
                self.job_results.put((None, None, str(error)))

        self.result = None
        self.job = threading.Thread(target=compute, daemon=True)
        self.job.start()
        self.status.set("正在计算内参和畸变…")
        self._update_controls()

    def apply(self):
        if self.result is None or self.worker is not None or self.job is not None:
            return
        try:
            from desktop.calibration import apply_calibration
            backup = apply_calibration(self.config_path, self.result, self.camera_source)
            self.config = load_config(self.config_path)
            self.status.set("已写入 {}；旧文件备份：{}。重启识别程序后生效。".format(self.config_path, backup))
        except Exception as error:
            self.status.set("写入失败：" + str(error))

    def close(self):
        if self.closing_at is None:
            self.closing_at = time.monotonic()
            self.stop()
            self._update_controls()

    def _show_frame(self, packet):
        from desktop.calibration import cv2
        self.latest = packet
        image = packet.image
        h, w = image.shape[:2]
        scale = min(max(1, self.preview.winfo_width()) / w,
                    max(1, self.preview.winfo_height()) / h, 1.0)
        if scale < 1:
            image = cv2.resize(image, (max(1, int(w * scale)), max(1, int(h * scale))))
        rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        header = "P6\n{} {}\n255\n".format(rgb.shape[1], rgb.shape[0]).encode("ascii")
        self.photo = tk.PhotoImage(data=header + rgb.tobytes(), format="PPM")
        self.preview.configure(image=self.photo, text="")
        found = packet.data[1] is not None
        self.frame_info.set("实际画面 {}×{}  |  {:.1f} FPS  |  {}".format(
            w, h, packet.fps, "已找到完整角点，可以采集" if found else "未找到完整角点，暂不能采集"))

    def _poll(self):
        if self.worker is not None:
            if not self.worker.stop_event.is_set() and self.closing_at is None:
                try:
                    packet = self.worker.frames.get_nowait()
                except queue.Empty:
                    pass
                else:
                    try:
                        self._show_frame(packet)
                    except Exception as error:
                        self.stop()
                        self.worker.error = "显示失败：" + str(error)
            if not self.worker.is_alive():
                error = self.worker.error
                self.worker = None
                self.latest = None
                self.photo = None
                self.preview.configure(image="", text="摄像头已停止")
                self.frame_info.set("")
                self.status.set(error or "相机已释放，可以计算标定或继续采集。")
                self._update_controls()
        if self.job is not None and not self.job.is_alive():
            self.result, self.result_path, error = self.job_results.get_nowait()
            self.job = None
            if error:
                self.status.set("标定失败：" + error)
            else:
                result = self.result
                matrix = result["calibration"]["camera_matrix"]
                text = "{}张，整体重投影 RMS={:.4f} 像素（不等于厘米精度）\n".format(result["sample_count"], result["rms_px"])
                text += "fx={:.3f}, fy={:.3f}, cx={:.3f}, cy={:.3f}\n".format(matrix[0][0], matrix[1][1], matrix[0][2], matrix[1][2])
                text += "畸变系数：{}\n".format(result["calibration"]["dist_coeffs"])
                text += "逐图误差：" + ", ".join("{}:{:.3f}px".format(i + 1, e) for i, e in enumerate(result["per_view_errors_px"]))
                text += "\n" + "\n".join(result.get("warnings", []))
                self._set_report(text)
                self.status.set("结果已保存到 {}。检查误差后，可点击“写入视觉配置”。".format(self.result_path))
            self._update_controls()
        if self.closing_at is not None:
            if (self.worker is None and self.job is None) or time.monotonic() - self.closing_at >= 2.0:
                self.root.destroy()
                return
        self.root.after(30, self._poll)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=default_path(), help="要读取/写入的视觉配置")
    parser.add_argument("--output", type=Path, help="原图与结果的保存目录")
    args = parser.parse_args(argv)
    try:
        from desktop import calibration
        load_config(args.config)
    except Exception as error:
        print("标定工具启动失败：" + str(error), file=sys.stderr)
        return 1
    root = tk.Tk()
    app = CalibrationApp(root, args.config, args.output)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        app.close()
        root.mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
