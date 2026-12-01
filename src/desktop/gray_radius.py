"""手推径向实验：连续保存前后灰度，并用人工打点关联实测半径。"""

import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import queue
import socket
from statistics import median
import threading
import time
import tkinter as tk
from tkinter import ttk


FRONT, REAR = "7", "8"
RATE_HZ = 20
POINT_SECONDS = 0.6
ROOT = Path(__file__).resolve().parents[2]


def acquire(port, stop, messages):
    """只向已运行的板端采集服务请求 ADC，不打开电机接口。"""
    trial = "gray-radius"
    error = None
    try:
        with socket.create_connection(("127.0.0.1", port), timeout=5) as connection:
            def send(**packet):
                connection.sendall((json.dumps(packet) + "\n").encode("utf-8"))

            with connection.makefile("r", encoding="utf-8") as frames:
                hello = json.loads(frames.readline())
                if (hello.get("type") != "hello" or hello.get("protocol") != 1
                        or not {int(FRONT), int(REAR)} <= set(hello["adc_channels"])):
                    raise ValueError("采集服务没有提供 ADC 7 和 ADC 8")
                if hello.get("simulated") is not False:
                    raise ValueError("当前连接是模拟采集服务")
                send(type="start", trial_id=trial, rate_hz=RATE_HZ,
                     adc_channels=[int(FRONT), int(REAR)], io_channels=[])
                sent_stop = False
                for line in frames:
                    packet = json.loads(line)
                    kind = packet["type"]
                    if kind == "error":
                        raise ValueError(packet["message"])
                    if kind == "sample":
                        messages.put(("sample", (packet, time.monotonic())))
                        if stop.is_set() and not sent_stop:
                            send(type="stop", trial_id=trial)
                            sent_stop = True
                    elif kind == "stopped":
                        if not sent_stop or not packet.get("complete"):
                            raise ConnectionError("采集提前停止：" + (packet.get("reason") or "连接中断"))
                        return
                raise ConnectionError("板端采集已断开")
    except (OSError, ValueError, KeyError, TypeError) as exc:
        error = str(exc)
    finally:
        messages.put(("stopped", error))


class Recording:
    def __init__(self, folder):
        self.started_at = datetime.now(timezone.utc).astimezone()
        self.folder = folder / self.started_at.strftime("%Y%m%d_%H%M%S_%f")
        self.folder.mkdir(parents=True, exist_ok=False)
        self.samples = (self.folder / "samples.jsonl").open("x", encoding="utf-8", buffering=1)
        self.origin_ns = None
        self.last_seq = None
        self.last_ns = None
        self.count = 0
        self.elapsed = 0.0
        self.points = 0
        self.point = None

    @staticmethod
    def append(file, entry):
        file.write(json.dumps(entry, ensure_ascii=False, separators=(",", ":")) + "\n")

    def add(self, packet, received_at):
        adc = packet["adc"]
        front, rear, seq, stamp = adc[FRONT], adc[REAR], packet["seq"], packet["t_end_ns"]
        if any(type(value) is not int or not 0 <= value <= 65535 for value in (front, rear)):
            raise ValueError("灰度 ADC 值无效")
        if self.count and (seq != self.last_seq + 1 or stamp <= self.last_ns):
            raise ValueError("采样帧不连续，已保留此前读数")
        if self.origin_ns is None:
            self.origin_ns = stamp
        self.elapsed = (stamp - self.origin_ns) / 1e9
        self.last_seq, self.last_ns = seq, stamp
        self.count += 1
        raw = {"seq": seq, "t_end_ns": stamp, "elapsed_s": self.elapsed, "adc7": front, "adc8": rear}
        self.append(self.samples, raw)
        point = self.point
        if point is None or received_at < point["requested_at"]:
            return None
        point["rows"].append(raw)
        first = point["rows"][0]
        if stamp - first["t_end_ns"] < POINT_SECONDS * 1e9 or len(point["rows"]) < 5:
            return None
        rows = point["rows"]
        entry = {
            "front_radius_cm": point["radius"],
            "first_seq": first["seq"], "last_seq": seq,
            "first_elapsed_s": first["elapsed_s"], "last_elapsed_s": self.elapsed,
            "sample_count": len(rows),
            "front_adc7_median": median(row["adc7"] for row in rows),
            "rear_adc8_median": median(row["adc8"] for row in rows),
        }
        with (self.folder / "points.jsonl").open("a", encoding="utf-8") as output:
            self.append(output, entry)
        self.points += 1
        self.point = None
        return entry

    def mark(self, radius):
        self.point = {"radius": radius, "requested_at": time.monotonic(), "rows": []}

    def close(self, error):
        self.samples.close()
        (self.folder / "summary.json").write_text(json.dumps({
            "started_at": self.started_at.isoformat(), "sample_count": self.count,
            "duration_s": self.elapsed, "point_count": self.points, "complete": error is None,
            "error": error, "unfinished_point": self.point is not None,
            "front_adc": int(FRONT), "rear_adc": int(REAR), "radius_anchor": "front_probe",
        }, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


class RadiusWindow:
    def __init__(self, root, port, output):
        self.root, self.port, self.output = root, port, output
        self.messages, self.stop = queue.Queue(), threading.Event()
        self.run = None
        self.error = None
        root.title("FightCar · 台面灰度径向采集")
        root.minsize(650, 275)
        panel = ttk.Frame(root, padding=16)
        panel.pack(fill="both", expand=True)
        self.status = tk.StringVar(value="等待开始")
        ttk.Label(panel, textvariable=self.status, font=("Microsoft YaHei UI", 13, "bold")).pack(anchor="w")
        self.values = tk.StringVar(value="前 ADC 7  —      后 ADC 8  —")
        ttk.Label(panel, textvariable=self.values, font=("Microsoft YaHei UI", 15)).pack(anchor="w", pady=10)
        row = ttk.Frame(panel)
        row.pack(fill="x")
        self.start_button = ttk.Button(row, text="开始记录", command=self.start)
        self.start_button.pack(side="left")
        self.stop_button = ttk.Button(row, text="停止并保存", command=self.request_stop, state="disabled")
        self.stop_button.pack(side="left", padx=8)
        ttk.Label(row, text="前灰度探头半径（cm）").pack(side="left", padx=(12, 4))
        self.radius = tk.StringVar(value="0")
        ttk.Entry(row, textvariable=self.radius, width=7).pack(side="left")
        self.mark_button = ttk.Button(row, text="记录此半径", command=self.mark, state="disabled")
        self.mark_button.pack(side="left", padx=8)
        self.detail = tk.StringVar(value="打点时，前灰度探头对准尺上的位置，停稳后点击并保持约 1 秒。")
        ttk.Label(panel, textvariable=self.detail, wraplength=610).pack(anchor="w", pady=(12, 6))
        self.folder_label = tk.StringVar()
        ttk.Label(panel, textvariable=self.folder_label, wraplength=610).pack(anchor="w")
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.after(60, self.poll)

    def start(self):
        if self.run is not None:
            return
        try:
            self.run = Recording(self.output)
        except OSError as error:
            self.status.set(f"无法开始记录 · {error}")
            return
        self.error = None
        self.stop.clear()
        self.start_button.state(["disabled"])
        self.stop_button.state(["!disabled"])
        self.status.set("正在连接板端采集")
        self.folder_label.set(str(self.run.folder))
        self.detail.set("从台面中心沿同一条线手推，已知位置用半径打点。")
        threading.Thread(target=acquire, args=(self.port, self.stop, self.messages), daemon=True).start()

    def mark(self):
        if self.run is None or not self.run.count or self.run.point is not None or self.stop.is_set():
            return
        try:
            radius = float(self.radius.get())
            if not math.isfinite(radius) or radius < 0:
                raise ValueError
        except ValueError:
            self.detail.set("请输入非负的半径，单位 cm。")
            return
        self.run.mark(radius)
        self.mark_button.state(["disabled"])
        self.detail.set(f"正在记录 {radius:g} cm · 请保持静止约 1 秒")

    def request_stop(self):
        self.stop.set()
        self.mark_button.state(["disabled"])
        self.stop_button.state(["disabled"])
        self.status.set("正在停止并保存")

    def finish(self, error):
        run, self.run = self.run, None
        if run is None:
            return
        error = self.error or error
        try:
            run.close(error)
        except OSError as exc:
            error = str(exc)
        self.start_button.state(["!disabled"])
        self.stop_button.state(["disabled"])
        self.mark_button.state(["disabled"])
        self.status.set("已保存" if error is None else f"采集结束 · {error}")
        extra = " · 最后一个点未录满" if run.point else ""
        self.detail.set(f"{run.count} 帧 · {run.points} 个半径点{extra}")

    def poll(self):
        while not self.messages.empty():
            kind, payload = self.messages.get_nowait()
            if kind == "stopped":
                self.finish(payload)
            elif self.run is not None and self.error is None:
                packet, received_at = payload
                try:
                    entry = self.run.add(packet, received_at)
                    self.values.set(f"前 ADC 7  {packet['adc'][FRONT]}      后 ADC 8  {packet['adc'][REAR]}")
                    if not self.stop.is_set():
                        self.status.set(f"记录中 · {self.run.elapsed:.1f} 秒 · {self.run.count} 帧")
                        if self.run.point is None:
                            self.mark_button.state(["!disabled"])
                    if entry is not None:
                        self.detail.set(f"已记 {entry['front_radius_cm']:g} cm · 前灰度中值 {entry['front_adc7_median']:g}")
                except (OSError, ValueError, KeyError, TypeError) as exc:
                    self.error = str(exc)
                    self.request_stop()
        self.root.after(60, self.poll)

    def close(self):
        if self.run is not None:
            self.stop.set()
            self.finish("窗口关闭")
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--output", type=Path, default=ROOT / "measurements" / "gray_radius")
    parser.add_argument("--auto-start", action="store_true", help="打开窗口后立即开始记录")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("端口须在 1～65535")
    root = tk.Tk()
    window = RadiusWindow(root, args.port, args.output)
    if args.auto_start:
        root.after_idle(window.start)
    root.mainloop()


if __name__ == "__main__":
    main()
