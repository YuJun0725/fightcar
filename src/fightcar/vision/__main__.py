"""独立相机/图片测试：python3 -m fightcar.vision，不加载比赛主流程。"""

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys
import time

from .config import load_config


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, help="默认使用 config/vision.json")
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--image", type=Path, help="读取一张图片，不打开相机")
    source.add_argument("--camera", help="覆盖配置中的相机编号/设备路径，如 0 或 /dev/video0")
    parser.add_argument("--frames", type=int, default=0, help="相机处理帧数，0 表示持续到 Ctrl+C")
    parser.add_argument("--save-image", type=Path, help="仅图片模式：保存带识别框的图片")
    args = parser.parse_args(argv)
    if args.frames < 0:
        parser.error("--frames 不能为负数")
    if args.save_image and not args.image:
        parser.error("--save-image 只能与 --image 一起使用")

    capture = None
    try:
        config = load_config(args.config)
        # 可选依赖放在解析参数后，--help 不要求安装 OpenCV，也不打开硬件。
        from .apriltag import annotate_frame, cv2, np
        from .pipeline import VisionPipeline

        cv2.setNumThreads(config["detector"]["opencv_threads"])
        pipeline = VisionPipeline(config)
        print("AprilTag {} / {} / 无电机控制".format(config["family"], pipeline.pose_status), file=sys.stderr)

        def process(frame, timestamp):
            started = time.monotonic()
            result = pipeline.detect(frame, timestamp_s=timestamp)
            record = {
                "frame_received_monotonic_s": timestamp,
                "processing_ms": (time.monotonic() - started) * 1000,
                "image_size": [frame.shape[1], frame.shape[0]],
                "pose_status": pipeline.pose_status,
                "detections": [asdict(item) for item in result.detections],
                "positions": [asdict(item) for item in result.positions],
                "warnings": list(result.warnings),
            }
            print(json.dumps(record, ensure_ascii=False, allow_nan=False), flush=True)
            return result.detections

        if args.image:
            # imdecode/tofile 支持 Windows 中文路径，也可直接用于 Linux。
            frame = cv2.imdecode(np.frombuffer(args.image.read_bytes(), dtype=np.uint8), cv2.IMREAD_COLOR)
            if frame is None:
                raise ValueError("无法读取图片：" + str(args.image))
            detections = process(frame, time.monotonic())
            if args.save_image:
                success, encoded = cv2.imencode(args.save_image.suffix, annotate_frame(frame, detections))
                if not success:
                    raise OSError("无法编码标注图片")
                args.save_image.parent.mkdir(parents=True, exist_ok=True)
                args.save_image.write_bytes(encoded.tobytes())
            return 0

        camera = config["camera"]
        device = args.camera if args.camera is not None else camera["source"]
        if isinstance(device, str) and device.isdecimal():
            device = int(device)
        capture = cv2.VideoCapture(device)
        if not capture.isOpened():
            raise RuntimeError("无法打开相机/视频：" + str(device))
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, camera["width"])
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, camera["height"])
        capture.set(cv2.CAP_PROP_FPS, camera["fps"])
        capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # 设备可能忽略，不能据此保证无积帧。
        count = 0
        while args.frames == 0 or count < args.frames:
            received, frame = capture.read()
            timestamp = time.monotonic()
            if not received or frame is None:
                raise RuntimeError("相机读取失败或视频已结束")
            process(frame, timestamp)
            count += 1
        return 0
    except KeyboardInterrupt:
        return 130
    except Exception as error:
        print("视觉测试失败：" + str(error), file=sys.stderr)
        return 1
    finally:
        if capture is not None:
            capture.release()


if __name__ == "__main__":
    sys.exit(main())
