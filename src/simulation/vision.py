"""虚拟视觉：理想几何位置用于流程测试；rendered 使用原有 AprilTag 流水线。"""

import math
from types import SimpleNamespace

from fightcar.models import PositionFrame
from .config import vision_config


class VirtualPositions:
    def __init__(self, world, renderer=None):
        self.world, self.renderer = world, renderer
        self.frame = None
        self.image = None
        self.detections = []
        self.frames = 0
        self.detected_frames = 0
        self.pipeline = None
        if renderer is not None:
            from fightcar.vision.pipeline import VisionPipeline
            self.pipeline = VisionPipeline(vision_config(world.cfg))

    def start(self):
        self.frame = None

    def close(self):
        pass

    def latest(self):
        w, c = self.world, self.world.cfg['camera']
        now = w.now
        if self.frame is not None and now-self.frame.timestamp < 1/c['fps']-1e-8:
            return self.frame
        if self.renderer is not None:
            image = self.renderer()
            result = self.pipeline.detect(image, now)
            positions, self.detections = result.positions, result.detections
            self.image = image
        else:
            positions = []
            eye, yaw = w.camera_pose()
            horizontal = math.tan(math.radians(c['horizontal_fov_deg']/2))
            vertical = horizontal*c['height']/c['width']
            for b in w.blocks:
                p = w.camera_position(b)
                if not (0.02 < p[2] <= c['range_m'] and abs(p[0]) < p[2]*horizontal
                        and abs(p[1]) < p[2]*vertical):
                    continue
                bx, by = b['xy_m']; bz = b['base_m']+b['size_m']/2
                delta = (bx-eye[0], by-eye[1], bz-eye[2])
                distance = math.sqrt(sum(v*v for v in delta))
                if w.cast(eye, tuple(v/distance for v in delta), distance, ignore=b['id']):
                    continue
                positions.append(SimpleNamespace(target_id='block:'+b['id'], kind='block',
                                                  position_m=p, raw_position_m=p))
        self.frame = PositionFrame(now, tuple(positions))
        self.frames += 1
        self.detected_frames += bool(positions)
        return self.frame
