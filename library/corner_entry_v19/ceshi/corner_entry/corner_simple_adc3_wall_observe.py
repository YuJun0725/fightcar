"""上台专用的围栏识别、相机重连和本机预览。"""
import base64
from collections import deque
from contextlib import contextmanager
from dataclasses import dataclass
import json
import math
from statistics import median
import threading
import time

from fightcar import corner_entry as corner


EDGE, CORNER, UNKNOWN = "直边", "角点", "待确认"
INSUFFICIENT_SPAN = "围栏上沿未充分覆盖车头中央"
MAX_AGE_S = .35


def adc5_far(raw, distance, limit):
    """优先使用距离标定，低于最远标定点的非零读数仍判远。"""
    if distance is None:
        return 0 < raw < 44
    return distance > limit


def adc_report(frames, cfg, high_near_cm):
    parts = []
    for name in ("high", "rear"):
        index = corner.NAMES.index(name)
        raw = "/".join(str(frame.raw[index]) for frame in frames)
        distances = []
        for frame in frames:
            value = frame.cm[name]
            if name == "high" and adc5_far(frame.raw[index], value, high_near_cm):
                distances.append("远")
            elif value is None:
                distances.append("?")
            elif math.isinf(value):
                distances.append("远")
            else:
                distances.append(f"{value:.0f}")
        parts.append(f"ADC{cfg['adc'][name]} {raw} → {'/'.join(distances)} cm")
    return " ｜ ".join(parts)


@dataclass(frozen=True)
class Sight:
    online: bool
    kind: str = UNKNOWN
    angle: float = None
    reason: str = ""
    sampled: bool = False


def confirm_sight(recent, angle_band, reason):
    """容许一帧漏检。直边与角点互相冲突时继续等待。"""
    detected = [(kind, angle) for _, kind, angle in recent if kind != UNKNOWN]
    if not detected:
        return Sight(True, reason=reason, sampled=True)

    kind = detected[-1][0]
    if any(sample_kind != kind for sample_kind, _ in detected):
        return Sight(True, reason="连续帧的直边与角点判定冲突")
    if len(detected) < max(2, len(recent) - 1):
        return Sight(True, reason="有效围栏帧不足")

    if len(detected) < len(recent):
        reason = f"{len(recent)} 帧中有 {len(detected)} 帧确认{kind}"
    if kind == EDGE:
        angles = [angle for _, angle in detected]
        if max(angles) - min(angles) > angle_band:
            return Sight(True, reason="围栏角度连续帧不稳定")
        return Sight(True, EDGE, median(angles), reason, sampled=True)
    return Sight(True, kind, reason=reason, sampled=True)


@dataclass(frozen=True)
class Rim:
    line: tuple
    angle: float
    slope: float
    center_y: float
    score: float
    support: float


def corner_point(left, right, width, height):
    ax, ay, bx, by = left.line
    cx, cy, dx, _ = right.line
    # 两条实际线段的内端点必须相邻，不能靠延长线跨过空白拼出角点。
    if abs(cx - bx) > .06 * width or abs(cy - by) > .05 * height:
        return None
    if (left.angle > -4 or right.angle < 4 or right.angle - left.angle < 13
            or ax > .40 * width or dx < .60 * width):
        return None
    x = width / 2 + (right.center_y - left.center_y) / (left.slope - right.slope)
    y = ay + left.slope * (x - ax)
    if (.27 * width <= x <= .73 * width and 0 <= y < height
            and max(abs(x - bx), abs(x - cx)) <= .05 * width):
        return round(x), round(y)
    return None


def rim_candidates(gray, edges, x0, y0, cfg, votes, cv2, np):
    height, width = gray.shape
    lines = cv2.HoughLinesP(edges, 1, np.pi / 180, votes,
                            minLineLength=round(width * .13), maxLineGap=round(width * .06))
    if lines is None:
        return []
    segments = sorted(lines.reshape(-1, 4).tolist(), key=lambda line: abs(line[2] - line[0]),
                      reverse=True)[:48]
    candidates = []
    offset = max(3, round(height * .016))
    samples = np.linspace(.06, .94, 24)
    for ax, ay, bx, by in segments:
        if ax > bx:
            ax, ay, bx, by = bx, by, ax, ay
        span = bx - ax
        if span < width * .13:
            continue
        slope = (by - ay) / span
        angle = math.degrees(math.atan(slope))
        if abs(angle) > cfg["max_angle_deg"]:
            continue
        ax, ay, bx, by = ax + x0, ay + y0, bx + x0, by + y0
        xs = np.rint(ax + samples * span).astype(int)
        ys = np.rint(ay + samples * (by - ay)).astype(int)
        depth = round(height * .07)
        visible = (ys >= offset) & (ys + depth < height)
        if visible.sum() < 17:
            continue
        xs, ys = xs[visible], ys[visible]
        above = gray[ys - offset, xs].astype(np.int16)
        below = gray[ys + offset, xs]
        contrast = above - below
        wall = ((below < cfg["dark_max"]) & (contrast >= cfg["contrast_min"])
                & (gray[ys + depth, xs] < cfg["dark_max"]))
        support = float(wall.mean())
        if support < cfg["min_support"]:
            continue
        score = span * support * min(1., float(np.median(contrast[wall])) / 60.)
        candidates.append(Rim((ax, ay, bx, by), angle, slope, ay + slope * (width / 2 - ax),
                              score, support))
    return sorted(candidates, key=lambda rim: rim.score, reverse=True)


def rim_rejection(gray, line, np):
    """检查边线高度和下方挡板厚度；近距由 ADC5 确认。"""
    height = gray.shape[0]
    x0, y0, x1, y1 = line
    # 当前相机安装位置：近墙上沿约在画面高度 63%，两次台面误检约在 75% 和 82%。
    # 在车头中心判断高度，避免把斜边较低的一端作为整条边的高度。
    center_y = y0 + (y1 - y0) * (gray.shape[1] / 2 - x0) / (x1 - x0)
    if center_y > .72 * height:
        return "边线位置过低，疑似台面前沿"
    t = np.linspace(.06, .94, 32)
    xs = np.rint(x0 + t * (x1 - x0)).astype(int)
    ys = y0 + t * (y1 - y0)
    rows = np.rint(ys + height * np.array([.08, .12])[:, None]).astype(int)
    valid = (rows[0] >= 0) & (rows[-1] < height)
    if valid.sum() < 16:
        return "边线过于靠近画面边缘"
    below1, below2 = gray[rows[:, valid], xs[valid]]
    if (np.maximum(below1, below2) <= 65).mean() < .55:
        return "下方深色挡板过窄，疑似远处围栏"
    return ""


def classify(image, cfg, target, *, preview=True):
    import cv2
    import numpy as np
    from fightcar.vision.wall_line import WallLine, annotate

    width = cfg["work_width"]
    if image.shape[1] != width:
        height = round(image.shape[0] * width / image.shape[1])
        image = cv2.resize(image, (width, height), interpolation=cv2.INTER_AREA)
    height = image.shape[0]
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    x0, y0, x1, y1 = [round(v * s) for v, s in zip(cfg["roi"], (width, height, width, height))]
    roi = cv2.GaussianBlur(gray[y0:y1, x0:x1], (5, 5), 0)
    edges = cv2.Canny(roi, 45, 110)
    candidates = rim_candidates(gray, edges, x0, y0, cfg, 27, cv2, np)
    kind, result, junction = classify_rims(candidates, width, height, cfg, cv2, np)
    if kind == UNKNOWN and result.reason == INSUFFICIENT_SPAN:
        # 上沿被背景打断时再试较短线段，要求画面上方仍有空间验证背景。
        candidates = rim_candidates(gray, edges, x0, y0, cfg, 23, cv2, np)
        candidate_kind, candidate, _ = classify_rims(candidates, width, height, cfg, cv2, np)
        if candidate_kind == EDGE and min(candidate.line[1], candidate.line[3]) >= .15 * height:
            kind, result = candidate_kind, candidate

    if kind == EDGE:
        reason = rim_rejection(gray, result.line, np)
        if reason:
            kind, result = UNKNOWN, WallLine(reason=reason)

    canvas = annotate(image, result, cfg, target) if preview else None
    if junction is not None and canvas is not None:
        left, right, point = junction
        for ax, ay, bx, by in (left, right):
            cv2.line(canvas, (ax, ay), (bx, by), (0, 150, 255), 2)
        cv2.circle(canvas, point, 5, (0, 0, 255), -1)
    return kind, result, canvas


def classify_rims(candidates, width, height, cfg, cv2, np):
    from fightcar.vision.wall_line import WallLine

    kind, result, junction = UNKNOWN, WallLine(), None
    if candidates:
        # 两条各自通过挡板明暗检查、并在中央实际相接的上沿才算角点。
        left_rims = [rim for rim in candidates if rim.angle <= -4]
        right_rims = [rim for rim in candidates if rim.angle >= 4]
        pairs = []
        for left in left_rims:
            for right in right_rims:
                point = corner_point(left, right, width, height)
                if point is not None:
                    pairs.append((left.score + right.score, left, right, point))
        if pairs:
            _, left, right, point = max(pairs, key=lambda pair: pair[0])
            junction = (left.line, right.line, point)
            kind, result = CORNER, WallLine(reason="中央检测到两段相接的围栏上沿")
        else:
            result = straight_edge(candidates, width, height, cfg, cv2, np)
            if result.line is not None:
                kind = EDGE

    return kind, result, junction


def straight_edge(candidates, width, height, cfg, cv2, np):
    from fightcar.vision.wall_line import WallLine

    partial = None
    for seed in candidates:
        group = [rim for rim in candidates if abs(rim.angle - seed.angle) <= 3
                 and abs(rim.center_y - seed.center_y) <= .025 * height]
        points = np.float32([point for rim in group for point in (rim.line[:2], rim.line[2:])])
        lo, hi = map(float, (points[:, 0].min(), points[:, 0].max()))
        if hi - lo < cfg["min_span_fraction"] * width:
            continue
        off_center = lo > .37 * width or hi < .63 * width
        if off_center:
            # 只补救跨过中心、跨度足够且明暗支持较强的长斜边。
            if (lo > .47 * width or hi < .53 * width or hi - lo < .38 * width
                    or seed.support < .65 or abs(seed.angle) < 5):
                continue
        if any(rim.score >= seed.score * .9 and abs(rim.angle - seed.angle) > 8
               and rim.line[0] <= .43 * width and rim.line[2] >= .57 * width for rim in candidates):
            if off_center:
                continue
            return WallLine(reason="车头中央有方向冲突的边线")
        vx, vy, cx, cy = map(float, cv2.fitLine(points, cv2.DIST_HUBER, 0, .01, .01).ravel())
        if abs(vx) < 1e-6:
            continue
        slope = vy / vx
        angle = math.degrees(math.atan(slope))
        line = (round(lo), round(cy + slope * (lo - cx)),
                round(hi), round(cy + slope * (hi - cx)))
        confidence = min(1., (hi - lo) / (.65 * width)) * seed.support
        if off_center:
            if partial is None and abs(angle) >= 5 and min(line[1], line[3]) >= .15 * height:
                partial = WallLine(angle, confidence, line, "长斜边跨过中心，部分上沿被遮挡")
            continue
        return WallLine(angle, confidence, line, "深色围栏上沿横跨车头中央")
    return partial if partial is not None else WallLine(reason=INSUFFICIENT_SPAN)


def rectifier(cv2, np, camera, width):
    cal = camera.get("calibration")
    if cal is None:
        return lambda image: image
    source_width, source_height = cal["image_size"]
    height = round(source_height * width / source_width)
    matrix = np.asarray(cal["camera_matrix"], float)
    small_matrix = matrix.copy()
    small_matrix[0] *= width / source_width
    small_matrix[1] *= height / source_height
    maps = cv2.initUndistortRectifyMap(matrix, np.asarray(cal["dist_coeffs"], float),
                                      None, small_matrix, (width, height), cv2.CV_16SC2)

    def rectify(image):
        if image.shape[:2] != (source_height, source_width):
            raise ValueError(f"相机画面尺寸 {image.shape[1]}×{image.shape[0]} 与标定不符")
        return cv2.remap(image, *maps, cv2.INTER_LINEAR)

    return rectify


@contextmanager
def camera_panel(root, port, source=None, target=None, *, capture_factory=None):
    import cv2
    import numpy as np
    from fightcar import wall_align_test as wall
    from fightcar.vision.capture import CameraUnavailable, LatestFrameCapture
    if capture_factory is None:
        capture_factory = LatestFrameCapture

    config = wall.load_config(root / "config/wall_align_test.json")
    detector, control = config["detector"], config["control"]
    # 一次提取全高度范围内的候选，上移搜索窗口覆盖贴墙时的高位边沿。
    x0, y0, x1, y1 = detector["roi"]
    detector = dict(detector, work_width=min(400, detector["work_width"]),
                    roi=[x0, min(.045, y0), x1, y1])
    if target is not None:
        control["target_angle_deg"] = target
    target = control["target_angle_deg"]
    angle_band = max(2., control["stable_band_deg"])
    camera = json.loads((root / "config/vision.json").read_text(encoding="utf-8-sig"))["camera"]
    if source is not None:
        camera["source"] = int(source) if source.isdecimal() else source
    rectify = rectifier(cv2, np, camera, detector["work_width"])

    panel = wall.Panel()
    recent = deque(maxlen=control["confirm_frames"])
    stopping = threading.Event()
    server = wall.start_server(panel, port) if port is not None else None

    def clear(error):
        with panel.lock:
            recent.clear()
            panel.observation = None
            panel.jpeg = None
            panel.error = str(error)

    def session():
        capture = capture_factory(cv2, camera, stopping, on_failure=clear).start()
        seq, preview_at = 0, 0.
        try:
            while not stopping.is_set():
                frame = capture.wait_latest(seq, timeout=.10)
                if frame is None:
                    continue
                seq = frame.sequence
                now = time.monotonic()
                if now - frame.timestamp_s > MAX_AGE_S:
                    continue
                preview = server is not None and now >= preview_at
                kind, result, canvas = classify(rectify(frame.image), detector, target, preview=preview)

                def publish():
                    with panel.lock:
                        if recent and frame.timestamp_s - recent[-1][0] > MAX_AGE_S:
                            recent.clear()
                        recent.append((frame.timestamp_s, kind, result.angle_deg))
                        panel.observation = wall.Observation(seq, frame.timestamp_s, result)
                        panel.error = None

                if not capture.commit(publish):
                    break
                if preview:
                    preview_at = now + .25
                    ok, data = cv2.imencode(".jpg", canvas, [cv2.IMWRITE_JPEG_QUALITY, 72])
                    if ok:
                        jpeg = "data:image/jpeg;base64," + base64.b64encode(data).decode("ascii")

                        def publish_preview():
                            with panel.lock:
                                panel.jpeg = jpeg

                        capture.commit(publish_preview)
        finally:
            capture.close()

    def worker():
        cv2.setNumThreads(1)
        while not stopping.is_set():
            try:
                session()
            except CameraUnavailable as error:
                clear(f"{error}，正在重连")
                stopping.wait(.35)
            except Exception as error:
                clear(error)
                return

    def read(after=0.):
        with panel.lock:
            obs = panel.observation
            now = time.monotonic()
            if panel.error or obs is None or now - obs.timestamp > MAX_AGE_S:
                return Sight(False, reason=panel.error or "相机画面未就绪或过期")
            reason = obs.result.reason
            if (len(recent) < recent.maxlen or recent[0][0] < after
                    or now - recent[0][0] > MAX_AGE_S):
                return Sight(True, reason=reason)
            return confirm_sight(recent, angle_band, reason)

    thread = threading.Thread(target=worker, daemon=True, name="corner-vision")
    thread.start()
    try:
        yield panel, read, control
    finally:
        stopping.set()
        if server is not None:
            server.shutdown()
            server.server_close()
        thread.join(2.5)
