"""读取采集服务，显示比赛程序对实车传感器的判断。"""

import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import queue
import socket
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk

SRC = Path(__file__).resolve().parents[1]
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from fightcar.config import default_path, edge_photo_config, load_config
from fightcar.models import DIRECTIONS, SensorSnapshot
from fightcar.perception.edge import EDGE_CORNERS, EdgeGuard, photo_edges
from fightcar.perception.platform import PlatformPerception


DIRECTION_NAMES = dict(zip(DIRECTIONS, ("前", "右", "后", "左")))
CORNER_NAMES = dict(zip(EDGE_CORNERS, ("左前", "右前", "右后", "左后")))
PLATFORM_NAMES = {"below": "台下", "partial": "仅一端上台", "on": "台上"}
SCENES = {
    "台下空旷": "below_clear",
    "车尾正对台阶": "rear_aligned_with_step",
    "车尾斜对（左后角更近）": "rear_angled_left_near",
    "车尾斜对（右后角更近）": "rear_angled_right_near",
    "车尾对围栏": "rear_facing_wall",
    "仅车尾在台上": "rear_on_platform",
    "整车在台上": "fully_on_platform",
    "台上左后触边": "rear_left_at_edge",
    "台上右后触边": "rear_right_at_edge",
}
SCENE_SECONDS = 3


def monitor(config, port, stop, reset, publish):
    sensors = config["sensors"]
    edge = edge_photo_config(sensors)
    gray_channels = set(sensors["gray_channels"])
    required_adc = gray_channels | set(sensors["distance_channels"])
    photo_channels = set(sensors["photo_channels"])
    edge_channels = set(edge["channels"]) if edge else set()
    perception, guard = PlatformPerception(config), EdgeGuard(config)
    with socket.create_connection(("127.0.0.1", port), timeout=6) as connection:
        with connection.makefile("r", encoding="utf-8") as frames:
            hello = json.loads(frames.readline())
            if hello.get("type") != "hello" or hello.get("protocol") != 1:
                raise ValueError("采集服务协议版本不兼容")
            adc_channels, io_channels = hello["adc_channels"], hello["io_channels"]
            missing_adc = required_adc - set(adc_channels)
            unavailable_io = (photo_channels | edge_channels) - set(io_channels)
            request = dict(type="start", trial_id="sensor-status", rate_hz=50,
                           adc_channels=adc_channels, io_channels=io_channels)
            connection.sendall((json.dumps(request) + "\n").encode("utf-8"))
            next_display = float("-inf")
            last_state = None
            for line in frames:
                if stop.is_set():
                    return
                packet = json.loads(line)
                if packet["type"] == "error":
                    raise ValueError(packet["message"])
                if packet["type"] != "sample":
                    continue
                if reset.is_set():
                    reset.clear()
                    perception, guard = PlatformPerception(config), EdgeGuard(config)
                    last_state = None
                raw_adc, raw_io = packet["adc"], packet["io"]
                adc = tuple(raw_adc.get(str(ch)) for ch in range(10))
                io = tuple(raw_io.get(str(ch)) for ch in range(8))
                started, now = packet["t_start_ns"] / 1e9, packet["t_end_ns"] / 1e9
                if not 0 <= now - started <= config["runtime"]["max_sensor_age_s"]:
                    raise ValueError("传感器批量读取超过比赛配置的有效期")
                snapshot = SensorSnapshot(started, adc, io)
                obs = None
                if not (missing_adc or unavailable_io & photo_channels):
                    obs = perception.observe(snapshot)
                hits = photo_edges(snapshot, sensors) if edge and not unavailable_io & edge_channels else None
                if not missing_adc & gray_channels:
                    guard.update(snapshot, now)
                gray_high = tuple(perception.gray_high)
                state = (gray_high, obs.candidates, obs.walls, obs.aligned) if obs else ()
                state += (hits, guard.ready, guard.reason)
                if state != last_state or now >= next_display:
                    publish((adc, io, obs, gray_high, hits, guard.ready, guard.reason,
                             sorted(missing_adc), sorted(unavailable_io), bool(hello.get("simulated"))))
                    last_state, next_display = state, now + 0.1
            if not stop.is_set():
                raise ConnectionError("采集服务已断开")


def channel_roles(sensors):
    edge = edge_photo_config(sensors)
    io = {ch: label + "横向光电" for ch, label in
          zip(sensors["photo_channels"], DIRECTION_NAMES.values())}
    if edge:
        io.update({ch: label + "朝下光电" for ch, label in
                   zip(edge["channels"], CORNER_NAMES.values())})
    adc = {ch: label + "测距" for ch, label in
           zip(sensors["distance_channels"], DIRECTION_NAMES.values())}
    adc.update(dict(zip(sensors["gray_channels"], ("前灰度", "后灰度"))))
    return io, adc


def follow_sample_log(path, stop, publish):
    """读取正在写入的本机记录，与采集器共用原始帧。"""
    with path.open("rb") as source:
        source.seek(0, 2)
        last_sample = time.monotonic()
        while not stop.is_set():
            position = source.tell()
            line = source.readline()
            if not line.endswith(b"\n"):
                source.seek(position)
                if time.monotonic() - last_sample >= 4:
                    raise ConnectionError("连续采集记录已超过 4 秒没有更新")
                stop.wait(0.05)
                continue
            if line.startswith(b"{"):  # 从写到一半的行尾开始时，等待下一帧。
                packet = json.loads(line)
                if packet.get("type") == "sample":
                    publish(packet)
                    last_sample = time.monotonic()


class SceneCapture:
    def __init__(self, label):
        self.label = label
        self.requested_at = datetime.now(timezone.utc)
        self.deadline = time.monotonic() + SCENE_SECONDS + 3
        self.samples = []
        self.duration = 0.0

    def add(self, packet):
        if not self.samples and datetime.fromisoformat(packet["received_at"]) < self.requested_at:
            return False  # 点击前已排队的帧不计入这次记录。
        if self.samples:
            previous = self.samples[-1]
            if (packet["trial_id"] != previous["trial_id"] or packet["seq"] != previous["seq"] + 1
                    or packet["t_end_ns"] <= previous["t_end_ns"]):
                raise ValueError("采集帧不连续，请重新记录")
            self.duration = (packet["t_end_ns"] - self.samples[0]["t_end_ns"]) / 1e9
        self.samples.append(packet)
        return self.duration >= SCENE_SECONDS

    def save(self, sample_log):
        directory = sample_log.parent / "scenes"
        directory.mkdir(exist_ok=True)
        scene = SCENES[self.label]
        stamp = self.requested_at.astimezone().strftime("%Y%m%d_%H%M%S_%f")
        path = directory / f"{stamp}_{scene}.json"
        data = {
            "schema_version": 1,
            "scene": scene,
            "scene_label": self.label,
            "source_log": sample_log.name,
            "duration_s": self.duration,
            "sample_count": len(self.samples),
            "samples": self.samples,
        }
        temporary = path.with_suffix(".tmp")
        temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        temporary.replace(path)
        return path


class StatusWindow:
    def __init__(self, root, config_path, port, sample_log=None):
        self.root, self.config_path, self.port = root, config_path, port
        self.sample_log = sample_log
        self.messages = queue.Queue()
        self.stop, self.reset = threading.Event(), threading.Event()
        self.io_roles, self.adc_roles = {}, {}
        self.sensors = None
        self.last_io, self.changed_io = {}, {}
        self.capture = None
        root.title("FightCar · 传感器通道测试" if sample_log else "FightCar · 实车传感器状态")
        width, height = (700, 490) if sample_log else (870, 540)
        root.minsize(width, height)
        root.columnconfigure(0, weight=1)
        root.rowconfigure(3, weight=1)
        style = ttk.Style(root)
        style.configure("Value.TLabel", font=("Microsoft YaHei UI", 15, "bold"))
        style.configure("Treeview", rowheight=25)

        bar = ttk.Frame(root, padding=(16, 12))
        bar.grid(row=0, column=0, sticky="ew")
        self.start_button = ttk.Button(bar, text="继续查看" if sample_log else "开始采集", command=self.start)
        self.start_button.pack(side="left")
        self.stop_button = ttk.Button(bar, text="暂停查看" if sample_log else "停止",
                                      command=self.stop.set, state="disabled")
        self.stop_button.pack(side="left", padx=8)
        if not sample_log:
            ttk.Button(bar, text="复位判定", command=self.reset.set).pack(side="left")
        self.connection = tk.StringVar(value="等待连接")
        ttk.Label(bar, textvariable=self.connection).pack(side="left", padx=12)
        source_label = "原始通道 · 记录场景时保持小车和挡板静止" if sample_log else str(config_path)
        ttk.Label(root, text=source_label).grid(row=1, column=0, sticky="w", padx=16, pady=(0, 8))

        cards = ttk.Frame(root, padding=(16, 8))
        self.values = {}
        if sample_log:
            self.make_scene_controls(root)
        else:
            cards.grid(row=2, column=0, sticky="ew")
            for index, title in enumerate(("台面状态", "台阶候选", "粗对台", "四角触边")):
                cards.columnconfigure(index, weight=1, uniform="cards")
                card = ttk.LabelFrame(cards, text=title, padding=(8, 6))
                card.grid(row=0, column=index, sticky="nsew", padx=(0, 6))
                value = tk.StringVar(value="—")
                self.values[title] = value
                ttk.Label(card, textvariable=value, style="Value.TLabel", wraplength=185).pack(anchor="w")

        tables = ttk.Frame(root, padding=(16, 0))
        tables.grid(row=3, column=0, sticky="nsew")
        tables.rowconfigure(0, weight=1)
        self.io_table = self.make_table(tables, 0, ("数字 IO", "配置用途", "电平"), (85, 130, 60))
        self.adc_table = self.make_table(tables, 1, ("模拟 ADC", "配置用途", "原始值", "判断用值"),
                                         (90, 95, 65, 75))
        if sample_log:
            self.io_table["displaycolumns"] = (0, 2)
            self.adc_table["displaycolumns"] = (0, 2)
            self.io_table.tag_configure("changed", background="#dcecff")
        self.details = tk.StringVar(value="配置中的用途和通道请与实车逐路核对")
        ttk.Label(root, textvariable=self.details, padding=(16, 8), wraplength=830).grid(
            row=4, column=0, sticky="ew")
        self.fill_table(self.io_table, {}, (None,) * 8)
        self.fill_table(self.adc_table, {}, (None,) * 10, {})
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.after(80, self.poll)
        if sample_log:
            root.after_idle(self.start)

    def make_scene_controls(self, root):
        controls = ttk.LabelFrame(root, text="场景记录", padding=(8, 6))
        controls.grid(row=2, column=0, sticky="ew", padx=16, pady=(0, 8))
        self.scene_picker = ttk.Combobox(controls, values=tuple(SCENES), state="readonly", width=26)
        self.scene_picker.grid(row=0, column=0)
        self.scene_picker.bind("<<ComboboxSelected>>", lambda event: self.update_record_button())
        self.record_button = ttk.Button(controls, text=f"记录 {SCENE_SECONDS} 秒",
                                        command=self.start_scene, state="disabled")
        self.record_button.grid(row=0, column=1, padx=8)
        self.scene_status = tk.StringVar(value="摆好小车后选择场景")
        ttk.Label(controls, textvariable=self.scene_status, wraplength=335).grid(
            row=0, column=2, sticky="w", padx=(2, 0))

    def update_record_button(self):
        ready = bool(self.last_io) and self.capture is None and self.scene_picker.get() in SCENES
        self.record_button.state(["!disabled"] if ready else ["disabled"])

    def start_scene(self):
        label = self.scene_picker.get()
        if self.capture is None and self.last_io and label in SCENES:
            self.capture = SceneCapture(label)
            self.scene_picker.state(["disabled"])
            self.scene_status.set(f"正在记录 · {SCENE_SECONDS} 秒")
            self.update_record_button()

    def end_scene(self, message):
        self.capture = None
        self.scene_picker.state(["!disabled"])
        self.scene_status.set(message)
        self.update_record_button()

    def record_packet(self, packet):
        try:
            complete = self.capture.add(packet)
            if complete:
                self.capture.save(self.sample_log)
                self.end_scene(f"已保存 · {self.capture.label} · {len(self.capture.samples)} 帧")
            else:
                remaining = SCENE_SECONDS - self.capture.duration
                self.scene_status.set(f"正在记录 · 还剩 {remaining:.1f} 秒")
        except (OSError, ValueError, KeyError, TypeError) as error:
            self.end_scene(f"未保存 · {error}")

    @staticmethod
    def make_table(parent, column, headings, widths):
        parent.columnconfigure(column, weight=1)
        table = ttk.Treeview(parent, columns=list(range(len(headings))), show="headings", height=10)
        table.grid(row=0, column=column, sticky="nsew", padx=(0, 8))
        for index, (name, width) in enumerate(zip(headings, widths)):
            table.heading(index, text=name)
            table.column(index, width=width, anchor="center")
        return table

    @staticmethod
    def fill_table(table, roles, readings, filtered=None):
        for channel, reading in enumerate(readings):
            row = [channel, roles.get(channel, "—"), "—" if reading is None else reading]
            if filtered is not None:
                value = filtered.get(channel)
                row.append("—" if value is None else f"{value:g}")
            if table.exists(str(channel)):
                table.item(str(channel), values=row)
            else:
                table.insert("", "end", str(channel), values=row)

    def start(self):
        config = None
        if self.sample_log:
            self.last_io, self.changed_io = {}, {}
        else:
            try:
                config = load_config(self.config_path)
            except (OSError, ValueError) as error:
                self.connection.set(f"配置错误 · {error}")
                return
            self.sensors = config["sensors"]
            self.io_roles, self.adc_roles = channel_roles(self.sensors)
        self.stop.clear()
        self.reset.clear()
        self.start_button.state(["disabled"])
        self.stop_button.state(["!disabled"])
        self.connection.set("正在读取连续采集记录" if self.sample_log else "正在连接采集服务")
        threading.Thread(target=self.read, args=(config,), daemon=True).start()

    def read(self, config):
        error = None
        try:
            if self.sample_log:
                follow_sample_log(self.sample_log, self.stop, self.messages.put)
            else:
                monitor(config, self.port, self.stop, self.reset, self.messages.put)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            if not self.stop.is_set():
                error = str(exc)
        finally:
            self.messages.put(("finished", error))

    def poll(self):
        latest = None
        while not self.messages.empty():
            item = self.messages.get_nowait()
            if isinstance(item, tuple) and item[0] == "finished":
                latest = None
                if self.sample_log:
                    self.last_io = {}
                    if self.capture is not None:
                        self.end_scene("采集中断 · 本次未保存")
                    self.update_record_button()
                status = "已暂停查看" if self.sample_log else "采集已停止"
                if item[1] is not None:
                    status = str(item[1])
                self.connection.set(status)
                self.details.set("可继续查看最新数据" if self.sample_log else "可重新开始采集，判定将重新初始化")
                self.start_button.state(["!disabled"])
                self.stop_button.state(["disabled"])
                for value in self.values.values():
                    value.set("—")
                self.fill_table(self.io_table, self.io_roles, (None,) * 8)
                self.fill_table(self.adc_table, self.adc_roles, (None,) * 10, {})
            else:
                latest = item
                if self.sample_log and self.capture is not None:
                    self.record_packet(item)
        if latest is not None:
            if self.sample_log:
                self.show_log(latest)
            else:
                self.show(latest)
        if self.capture is not None and time.monotonic() >= self.capture.deadline:
            self.end_scene("未收齐 3 秒数据 · 请重新记录")
        self.root.after(80, self.poll)

    def show_log(self, packet):
        adc = tuple(packet["adc"].get(str(ch)) for ch in range(10))
        values = packet["io"]
        io = tuple(values.get(str(ch)) for ch in range(8))
        self.fill_table(self.io_table, {}, io)
        self.fill_table(self.adc_table, {}, adc, {})
        changed = {ch: value for ch, value in values.items() if ch in self.last_io and value != self.last_io[ch]}
        if changed:
            self.changed_io = changed
        for ch in values:
            self.io_table.item(ch, tags=("changed",) if ch in self.changed_io else ())
        self.last_io = values
        self.update_record_button()
        self.connection.set(f"实时更新 · 第 {packet['seq']} 帧")
        last = "、".join(f"IO {ch} 变为 {value}" for ch, value in self.changed_io.items())
        self.details.set(f"最近电平变化　{last or '等待探头触发'}")

    def show(self, data):
        adc, io, obs, gray_high, hits, gray_ready, gray_fault, missing_adc, missing_io, simulated = data
        self.connection.set("采集中 · 模拟数据" if simulated else "采集中 · 鲁班猫")
        platform = PLATFORM_NAMES[obs.platform] if obs else "判定不可用"
        if obs and obs.platform == "partial":
            platform = "仅前端上台" if gray_high[0] else "仅后端上台"
        self.values["台面状态"].set(platform)
        candidates = "、".join(DIRECTION_NAMES[key] for key in obs.candidates) if obs else "—"
        self.values["台阶候选"].set(candidates or "无")
        aligned = DIRECTION_NAMES.get(obs.aligned, "") if obs else ""
        self.values["粗对台"].set(aligned + "方对台" if aligned else "未对准" if obs else "—")
        corners = "、".join(CORNER_NAMES[key] for key, hit in zip(EDGE_CORNERS, hits) if hit) if hits else ""
        self.values["四角触边"].set((corners or "无") if hits is not None else "未配置或不可读")
        filtered = dict(zip(self.sensors["distance_channels"], obs.distance_adc)) if obs else {}
        self.fill_table(self.io_table, self.io_roles, io)
        self.fill_table(self.adc_table, self.adc_roles, adc, filtered)
        gray = gray_fault or ("灰度保护已就绪" if gray_ready else "等待前后灰度确认")
        walls = "、".join(DIRECTION_NAMES[key] for key in obs.walls) if obs else "—"
        details = f"测距判近方向 · {walls or '无'}    |    {gray}"
        if missing_adc or missing_io:
            details = f"采集服务缺少配置通道 · ADC {missing_adc}  IO {missing_io}"
        self.details.set(details)

    def close(self):
        self.stop.set()
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=default_path(), help="本机机器人配置")
    parser.add_argument("--port", type=int, default=8766, help="本机 SSH 隧道端口")
    parser.add_argument("--sample-log", type=Path, help="查看正在写入的原始采集记录")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("端口须在 1～65535")
    root = tk.Tk()
    StatusWindow(root, args.config, args.port, args.sample_log)
    root.mainloop()


if __name__ == "__main__":
    main()
