"""Combine calibrated tag positions and YOLO observations from the same camera frame."""
import math
import time

from .block_tag_fusion import BlockTagFusion
from .config import load_config
from .pipeline import VisionPipeline


class BlockBridge:
    def __init__(self, options, calibration, tag_config):
        cfg = load_config(tag_config)
        width, height = calibration['image_size']
        cfg['camera'].update(calibration=calibration, width=width, height=height)
        if not cfg['multi_tag_fusion']['same_id_instances'] or not cfg['block_center_offset_m']:
            raise ValueError('续跟需要方块实例跟踪和真实中心偏移')
        self.fusion = BlockTagFusion(options)
        # A real tag returning during a bridge must still be eligible for 3D matching.
        tracking = cfg['multi_tag_fusion']
        tracking['instance_max_gap_s'] = max(tracking.get('instance_max_gap_s', .4), options['hold_s'])
        self.pipeline = VisionPipeline(cfg)
        if self.pipeline.pose_status != 'ready':
            raise ValueError('请先配置相机和标签尺寸')
        self.owner = None
        self.fx, _, self.cx = calibration['camera_matrix'][0]

    def detect(self, frame, targets, stamp):
        h, w = frame.shape[:2]
        result = self.pipeline.detect(frame, stamp)
        tags = []
        for d in result.detections:
            xs, ys = zip(*d.corners_px)
            tags.append(dict(id=d.tag_id, center=[d.center_px[0]/w, d.center_px[1]/h],
                             bbox=[min(xs)/w, min(ys)/h, max(xs)/w, max(ys)/h]))
        boxes = []
        cars = []
        for t in targets:
            if t['class_name'] == 'block':
                x1, y1, x2, y2 = t['bbox_xyxy']
                boxes.append([x1/w, y1/h, x2/w, y2/h])
            elif t['class_name'] == 'car':
                cars.append(t['center_px'][0])
        blocks = [dict(id=p.target_id, tag_ids=p.tag_ids, xyz_m=p.position_m,
                       raw_distance_m=math.hypot(*p.raw_position_m))
                  for p in result.positions if p.kind == 'block']
        # 前置相机的单对手场景。未测出距离的标签和 YOLO 块框也算看到了块。
        # 保留原始观测类别，避免选块器过滤标签后把目标冲突当成空帧。
        if boxes or tags or blocks:
            car_status = "block_or_tag"
        elif len(cars) > 1:
            car_status = "multiple"
        else:
            car_status = "single" if cars else "empty"
        car_angle = self.bearing_deg(cars[0]) if car_status == "single" else None
        record = dict(state='live', timestamp_s=stamp, pose_status='ready', center_geometry=True,
                      bridge_id=self.fusion.cfg['target_tag_id'],
                      tags=tags, blocks=blocks, warnings=result.warnings, car_only_angle_deg=car_angle,
                      car_status=car_status, car_count=len(cars), block_box_count=len(boxes))
        self.bind(record, boxes, w, time.monotonic())
        return record

    def bearing_deg(self, pixel_x):
        return math.degrees(math.atan2(pixel_x - self.cx, self.fx))

    def bind(self, record, boxes, width, now):
        # A readable ID alone cannot identify a particular instance when several share it.
        stamp = record['timestamp_s']
        cfg = self.fusion.cfg
        wanted = cfg['target_tag_id']
        visible = [t for t in record['tags'] if t['id'] == wanted]
        real = [p for p in record['blocks'] if wanted in p['tag_ids']]
        if visible:
            if len(real) != 1 or len(visible) != real[0]['tag_ids'].count(wanted):
                self.owner = None
                self.fusion.reset()
                record['binding'] = 'ambiguous'
                return
            if self.owner != real[0]['id']:
                self.fusion.reset()
            self.owner = real[0]['id']
        result = self.fusion.update(stamp, stamp, now, record['tags'], boxes)
        record['binding'] = result['state']
        if result['state'] == 'conflict':
            record['blocks'] = []
            record['warnings'] = [result['reason']]
        if result['state'] == 'yolo_bridge' and self.owner and not real:
            x = result['center_normalized'][0] * width
            last = result['last_tag_timestamp_s']
            record['bridge'] = dict(instance=self.owner, tag_id=wanted, tag_at=last,
                                    until=last+cfg['hold_s'],
                                    angle_deg=self.bearing_deg(x))
        elif result['state'] not in ('tag', 'confirming'):
            self.owner = None
