"""电脑端棋盘格标定计算、结果保存及视觉配置更新；不随板端程序部署。"""

from dataclasses import asdict, dataclass
import json
import math
import os
from pathlib import Path
import tempfile
import uuid

import cv2
import numpy as np

from fightcar.vision.config import validate_config


@dataclass(frozen=True)
class BoardSpec:
    """cols/rows 是内角点数量，格子数量分别多一列/行。"""

    cols: int = 9
    rows: int = 6
    square_size_mm: float = 20.0

    def validate(self):
        for name in ("cols", "rows"):
            value = getattr(self, name)
            if type(value) is not int or not 3 <= value <= 30:
                raise ValueError("棋盘格内角点 {} 必须为 3～30 的整数".format(name))
        if (isinstance(self.square_size_mm, bool)
                or not isinstance(self.square_size_mm, (int, float))
                or not math.isfinite(self.square_size_mm) or self.square_size_mm <= 0):
            raise ValueError("方格边长必须为有限正数，单位 mm")

    def object_points(self):
        self.validate()
        points = np.zeros((self.rows * self.cols, 3), dtype=np.float32)
        points[:, :2] = np.mgrid[0:self.cols, 0:self.rows].T.reshape(-1, 2)
        points *= self.square_size_mm / 1000.0
        return points


def find_corners(frame, board):
    """返回原分辨率亚像素角点 Nx1x2；没有完整棋盘格时返回 None。"""
    board.validate()
    if not isinstance(frame, np.ndarray) or frame.dtype != np.uint8 or not frame.size:
        raise ValueError("frame 必须是非空 uint8 图像")
    if frame.ndim == 2:
        gray = frame
    elif frame.ndim == 3 and frame.shape[2] == 3:
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    else:
        raise ValueError("frame 必须是灰度或三通道 BGR 图像")
    found, corners = cv2.findChessboardCorners(
        gray, (board.cols, board.rows),
        cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK)
    if not found:
        return None
    criteria = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    return cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1), criteria)


def _image_size(value):
    if (not isinstance(value, (list, tuple)) or len(value) != 2
            or any(type(item) is not int or item <= 0 for item in value)):
        raise ValueError("image_size 必须为 [宽, 高] 两个正整数")
    return tuple(value)


def calibrate_samples(image_points, image_size, board):
    """使用所有保留样本求解，不自动删异常图；返回的像素误差不是测距精度。"""
    board.validate()
    width, height = _image_size(image_size)
    if len(image_points) < 10:
        raise ValueError("至少采集 10 张不同位置和倾斜角度的有效棋盘格图像")
    checked = []
    expected = board.rows * board.cols
    for index, sample in enumerate(image_points):
        points = np.asarray(sample, dtype=np.float32)
        if points.shape not in ((expected, 2), (expected, 1, 2)) or not np.isfinite(points).all():
            raise ValueError("第 {} 张角点数量/形状错误或包含非有限值".format(index + 1))
        points = points.reshape(expected, 1, 2)
        xy = points[:, 0]
        if (np.any(xy[:, 0] < 0) or np.any(xy[:, 0] >= width)
                or np.any(xy[:, 1] < 0) or np.any(xy[:, 1] >= height)):
            raise ValueError("第 {} 张角点超出图像，检查是否混入不同分辨率".format(index + 1))
        if cv2.contourArea(cv2.convexHull(points)) < 25:
            raise ValueError("第 {} 张角点退化或棋盘格过小".format(index + 1))
        # 棋盘格可被正反方向排序；两种次序都不能把同一画面算成新姿态。
        if any(min(float(np.sqrt(np.mean((points - old) ** 2))),
                   float(np.sqrt(np.mean((points[::-1] - old) ** 2)))) < 1.0 for old in checked):
            raise ValueError("第 {} 张与已有样本几乎相同，请改变位置、距离或倾斜角度".format(index + 1))
        checked.append(points.copy())

    objects = [board.object_points() for _ in checked]
    rms, matrix, distortion, rvecs, tvecs = cv2.calibrateCamera(
        objects, checked, (width, height), None, None,
        flags=0,
        criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-9))
    if (not math.isfinite(rms) or not np.isfinite(matrix).all()
            or not np.isfinite(distortion).all()
            or not 0 < matrix[0, 0] < 100 * width
            or not 0 < matrix[1, 1] < 100 * height
            or not -width < matrix[0, 2] < 2 * width
            or not -height < matrix[1, 2] < 2 * height):
        raise ValueError("标定结果退化，请增加明显倾斜、不同距离和画面边缘的样本")

    per_view = []
    normals = []
    for points, pixels, rotation, translation in zip(objects, checked, rvecs, tvecs):
        projected = cv2.projectPoints(points, rotation, translation, matrix, distortion)[0]
        per_view.append(float(np.sqrt(np.mean(np.sum((projected - pixels) ** 2, axis=2)))))
        normals.append(cv2.Rodrigues(rotation)[0][:, 2])
    # 全部正对棋盘并平移，不能约束焦距；角点噪声可能掩盖病态，需检查姿态跨度。
    angles = [math.degrees(math.acos(float(np.clip(abs(np.dot(a, b)), -1, 1))))
              for a in normals for b in normals]
    if max(angles) < 5.0:
        raise ValueError("棋盘格倾斜角度变化不足，请分别绕水平和竖直方向倾斜后重新采集")

    all_points = np.concatenate(checked)
    coverage = float(cv2.contourArea(cv2.convexHull(all_points))) / (width * height)
    warnings = ["重投影误差只表示这些标定样本的像素拟合误差，不等于实际测距误差。"]
    if rms > 1.0 or max(per_view) > 2.0:
        warnings.append("重投影误差偏大，请检查模糊、反光、棋盘平整度及每张误差后重新采集。")
    if coverage < 0.35:
        warnings.append("角点覆盖画面范围较小，建议补充靠近四角和边缘的清晰样本。")
    return {
        "calibration": {
            "image_size": [width, height],
            "camera_matrix": matrix.tolist(),
            "dist_coeffs": distortion.reshape(-1).tolist(),
        },
        "rms_px": float(rms),
        "per_view_errors_px": per_view,
        "sample_count": len(checked),
        "board": asdict(board),
        "coverage_fraction": coverage,
        "warnings": warnings,
    }


def _atomic_write(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    descriptor, temporary = tempfile.mkstemp(prefix="." + path.name + ".", suffix=".tmp", dir=str(path.parent))
    try:
        with os.fdopen(descriptor, "wb") as stream:
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, str(path))
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def calibrate_photos(paths, board):
    """从板端或本机保存的原分辨率棋盘格照片标定。"""
    size = None
    points, used, discarded = [], [], []
    for path in map(Path, paths):
        data = np.frombuffer(path.read_bytes(), dtype=np.uint8)
        image = cv2.imdecode(data, cv2.IMREAD_GRAYSCALE) if data.size else None
        if image is None:
            discarded.append(path.name)
            continue
        current_size = (image.shape[1], image.shape[0])
        if size is not None and current_size != size:
            raise ValueError(f"照片尺寸与本组不一致：{path.name}")
        size = current_size
        corners = find_corners(image, board)
        if corners is None:
            discarded.append(path.name)
        else:
            points.append(corners)
            used.append(path.name)
    if len(points) < 10:
        raise ValueError(f"有效棋盘格照片只有 {len(points)} 张，至少需要 10 张；跳过 {len(discarded)} 张")
    result = calibrate_samples(points, size, board)
    result["sample_files"] = used
    if discarded:
        result["warnings"].append("未检测到完整棋盘格或无法解码，已跳过：" + "、".join(discarded))
    return result


def save_result(result, path):
    """保存完整标定记录；JSON 禁止 NaN/Infinity，写入失败保留旧文件。"""
    data = (json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n").encode("utf-8")
    _atomic_write(path, data)


def apply_calibration(config_path, result, camera_source=None):
    """读取当前配置后合并；先备份，原子更新，返回原配置备份路径。"""
    path = Path(config_path)
    before = path.read_bytes()
    config = json.loads(before.decode("utf-8-sig"))
    validate_config(config)
    calibration = result["calibration"]
    width, height = _image_size(calibration["image_size"])
    config["camera"]["calibration"] = calibration
    config["camera"]["width"] = width
    config["camera"]["height"] = height
    if camera_source is not None:
        config["camera"]["source"] = camera_source
    validate_config(config)
    data = (json.dumps(config, ensure_ascii=False, indent=2, allow_nan=False) + "\n").encode("utf-8")
    backup = path.with_name(path.name + "." + uuid.uuid4().hex[:12] + ".bak")
    # 独占创建备份；失败时不触碰现有配置。
    with backup.open("xb") as stream:
        stream.write(before)
    _atomic_write(path, data)
    return backup


def make_board_svg(board):
    """生成毫米单位的可打印矢量棋盘；打印后仍须尺量实际格长。"""
    board.validate()
    size = float(board.square_size_mm)
    margin = 15.0
    width = (board.cols + 1) * size + margin * 2
    height = (board.rows + 1) * size + margin * 2 + 15
    parts = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="{}mm" height="{}mm" viewBox="0 0 {} {}">'.format(
            width, height, width, height),
        '<rect width="100%" height="100%" fill="white"/>',
    ]
    for row in range(board.rows + 1):
        for col in range(board.cols + 1):
            if (row + col) % 2 == 0:
                parts.append('<rect x="{}" y="{}" width="{}" height="{}" fill="black"/>'.format(
                    margin + col * size, margin + row * size, size, size))
    text_y = margin + (board.rows + 1) * size + 8
    parts += [
        '<text x="15" y="{}" font-size="4" font-family="sans-serif">{} x {} inner corners; square {} mm</text>'.format(
            text_y, board.cols, board.rows, size),
        '<text x="15" y="{}" font-size="3.5" font-family="sans-serif">Print at 100%, no fit-to-page. Measure squares after printing.</text>'.format(text_y + 6),
        '</svg>',
    ]
    return "\n".join(parts) + "\n"
