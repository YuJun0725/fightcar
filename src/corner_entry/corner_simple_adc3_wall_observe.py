"""首次找边的视觉观察与五帧 ADC 诊断。网页只绑定本机。"""
import base64
from collections import deque
from contextlib import contextmanager
from dataclasses import replace
import json
import math
import threading
import time

from fightcar import corner_entry as corner


def adc_report(frames, settled, cfg, alignment):
    parts = []
    for name in ("low_left", "low_right", "high", "rear"):
        index = corner.NAMES.index(name)
        raw = [f.raw[index] for f in frames]
        cm = settled[name]
        if cm is None:
            fallback = alignment["rear_calibration" if name == "rear" else "front_calibration"]
            spec = cfg["calibration_overrides"].get(name, fallback)
            points = sorted(spec.get("points", []))
            reasons = []
            for f, value in zip(frames, raw):
                reason = f.range_status[name]
                if reason == "标定范围外" and points:
                    lo, hi = points[0], points[-1]
                    if value < lo[0] or value > hi[0]:
                        endpoint, other = (lo, hi) if value < lo[0] else (hi, lo)
                        side = "近端" if endpoint[1] < other[1] else "远端"
                        reason = f"超出{side}标定范围"
                if f.cm[name] is None:
                    reasons.append(reason)
            if len(reasons) == len(raw) and len(set(reasons)) == 1:
                distance = f"距离未知（{reasons[0]}）"
            else:
                detail = "、".join(dict.fromkeys(reasons))
                distance = "复读不稳定" + (f"（含{detail}）" if detail else "")
        elif math.isinf(cm):
            distance = "已确认远值"
        else:
            distance = f"{cm:.1f} cm"
        parts.append(f"ADC{cfg['adc'][name]} 原始 {'/'.join(map(str, raw))} → {distance}")
    return " ｜ ".join(parts)


def apex(left, right, width):
    """两段实测线段必须在车头中央附近相接，且呈内角的上凸形状。"""
    if left is None or right is None:
        return None
    x1, y1, x2, y2 = left
    x3, y3, x4, y4 = right
    if x2 <= x1 or x4 <= x3:
        return None
    m1, m2 = (y2-y1)/(x2-x1), (y4-y3)/(x4-x3)
    if m1 >= -.035 or m2 <= .035 or m2-m1 < .14:
        return None
    x = (y3 - m2*x3 - y1 + m1*x1) / (m1-m2)
    if not .30*width <= x <= .70*width:
        return None
    if abs(x-x2) > .14*width or abs(x-x3) > .14*width:
        return None
    return round(x), round(y1 + m1*(x-x1))


def has_dark_wall_below(image, line, dark_max):
    """Require a dark face below the rim, not just a thin dark stripe."""
    import cv2
    import numpy as np

    height, _ = image.shape[:2]
    ax, ay, bx, by = line
    xs = np.rint(np.linspace(ax + .1 * (bx - ax), bx - .1 * (bx - ax), 40)).astype(int)
    line_y = ay + (xs - ax) * (by - ay) / (bx - ax)
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    for fraction in (.045, .10):
        ys = np.rint(line_y + fraction * height).astype(int)
        visible = ys < height
        if visible.sum() < 30 or (gray[ys[visible], xs[visible]] < dark_max).mean() < .65:
            return False
    return True


def classify(image, cfg, target):
    x0, y0, x1, y1 = cfg["roi"]
    if y0 > .07:
        top = dict(cfg, roi=[x0, .07, x1, min(.49, y1)],
                   min_span_fraction=max(.40, cfg["min_span_fraction"]))
        above = classify_region(image, top, target)
        kind, result, _ = above
        if kind == "角点" or (kind == "直边" and abs(result.angle_deg - target) <= 20):
            return above
    return classify_region(image, cfg, target)


def classify_region(image, cfg, target):
    from fightcar.vision.wall_line import annotate, detect_wall
    import cv2

    whole, small = detect_wall(image, cfg)
    width = small.shape[1]
    x0, y0, x1, y1 = cfg["roi"]
    segments = []
    for start, end in ((x0, min(.67, x1)), (max(.33, x0), x1)):
        if end <= start:
            segments.append(None)
            continue
        half = dict(cfg, roi=[start, y0, end, y1], min_span_fraction=.17)
        line, _ = detect_wall(image, half)
        segments.append(line.line)
    point = apex(*segments, width)
    canvas = annotate(small, whole, cfg, target)
    if point is not None:
        for ax, ay, bx, by in segments:
            cv2.line(canvas, (ax, ay), (bx, by), (0, 150, 255), 3)
        cv2.circle(canvas, point, 6, (0, 0, 255), -1)
        return "角点", replace(whole, angle_deg=None, reason="中央内角候选"), canvas
    if whole.line is None:
        return "待确认", whole, canvas

    left, _, right, _ = whole.line
    spans_center = left <= .35 * width and right >= .65 * width
    partial_wall = (left <= .42 * width and right >= .58 * width
                    and whole.confidence >= .50 and abs(whole.angle_deg - target) <= 12)
    span_text = f"边线范围 {left/width:.0%}～{right/width:.0%}"
    if not (spans_center or partial_wall):
        return "待确认", replace(whole, reason=f"边线未充分覆盖中央（{span_text}）"), canvas
    if not has_dark_wall_below(small, whole.line, cfg["dark_max"]):
        return "待确认", replace(whole, reason="边线下方未看到足够的深色挡板"), canvas
    reason = "单条围栏边沿横跨车头中央" if spans_center else f"围栏一端可见，边沿通过中央（{span_text}）"
    return "直边", replace(whole, reason=reason), canvas


@contextmanager
def camera_panel(root, port):
    import cv2
    import numpy as np
    from fightcar import wall_align_test as wall
    from fightcar.vision.capture import LatestFrameCapture
    cfg = wall.load_config(root / "config/wall_align_test.json")
    camera = json.loads((root / "config/vision.json").read_text(encoding="utf-8-sig"))["camera"]
    count = cfg["control"]["confirm_frames"]
    panel = wall.Panel()
    recent = deque(maxlen=count)
    stopping = threading.Event()
    server = wall.start_server(panel, port)

    def worker():
        capture = None
        try:
            cv2.setNumThreads(1)
            capture = LatestFrameCapture(cv2, camera, stopping).start()
            seq, maps = 0, None
            while not stopping.is_set():
                frame = capture.wait_latest(seq)
                if frame is None:
                    continue
                image, seq = frame.image, frame.sequence
                cal = camera.get("calibration")
                if cal:
                    size = tuple(cal["image_size"])
                    if size != (image.shape[1], image.shape[0]):
                        raise ValueError("画面大小与标定不符")
                    if maps is None:
                        k = np.asarray(cal["camera_matrix"], float)
                        maps = cv2.initUndistortRectifyMap(k, np.asarray(cal["dist_coeffs"], float),
                                                          None, k, size, cv2.CV_32FC1)
                    image = cv2.remap(image, *maps, cv2.INTER_LINEAR)
                kind, result, canvas = classify(image, cfg["detector"], cfg["control"]["target_angle_deg"])
                ok, data = cv2.imencode(".jpg", canvas)
                if not ok:
                    raise ValueError("观察画面编码失败")
                jpeg = "data:image/jpeg;base64," + base64.b64encode(data).decode("ascii")
                with panel.lock:
                    recent.append((frame.timestamp_s, kind))
                    panel.observation = wall.Observation(seq, frame.timestamp_s, result)
                    panel.jpeg = jpeg
        except Exception as error:
            with panel.lock:
                panel.error = str(error)
                recent.clear()
        finally:
            if capture is not None:
                capture.close()

    def stable(after):
        with panel.lock:
            if panel.error:
                raise RuntimeError(panel.error)
            now = time.monotonic()
            if (len(recent) == count and recent[0][0] >= after
                    and now - recent[-1][0] <= wall.MAX_AGE_S
                    and all(kind == recent[-1][1] for _, kind in recent)):
                return recent[-1][1]
        return None

    thread = threading.Thread(target=worker, daemon=True)
    thread.start()
    try:
        yield panel, stable
    finally:
        stopping.set()
        thread.join(3)
        server.shutdown()
        server.server_close()
