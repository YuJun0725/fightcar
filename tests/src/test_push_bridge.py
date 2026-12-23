"""Synthetic tag loss, including the real selector, motion loop and front edge hook."""
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src'))
from fightcar import approach_test as approach
from fightcar.target_selection import LockedTargetSelector
from fightcar.vision.block_bridge import BlockBridge
from fightcar.vision.block_tag_fusion import BlockTagFusion


class BridgeTests(unittest.TestCase):
    def setUp(self):
        self.time = 0.
        self.cfg = approach.load_config(ROOT/'config/approach_test.json')
        self.cfg.update(yolo_bridge=True, forward_sign=-1, forward_speed=400,
                        lost_forward_s=1., timeout_s=1.2)
        self.options = json.loads((ROOT/'config/block_bridge.json').read_text(encoding='utf-8'))
        self.vision = BlockBridge.__new__(BlockBridge)
        self.vision.fusion = BlockTagFusion(self.options)
        self.vision.owner = None
        self.vision.cx, self.vision.fx = 500, 700
        self.selector = LockedTargetSelector(2, clock=lambda: self.time, log=lambda _: None)
        self.box = [.4, .2, .8, .8]
        self.commands = []
        self.logs = []

    def frame(self, t, tag=0, boxes=None, owner='instance:a:1'):
        tags = [] if tag is None else [dict(id=tag, center=[.55,.5], bbox=[.5,.4,.6,.6])]
        blocks = [] if tag is None else [dict(id=owner, tag_ids=[tag], xyz_m=[0,0,.85], raw_distance_m=.85)]
        record = dict(state='live', pose_status='ready', center_geometry=True, tags=tags,
                      blocks=blocks, timestamp_s=t)
        self.vision.bind(record, [self.box] if boxes is None else boxes, 1000, t)
        self.time = t
        selected = self.selector.select(record, 0)
        return approach.bridge_view(approach.parse_view(selected, 0), record,
                                    self.selector.locked_id, 0)

    def trial(self, observations, edge_at=None):
        self.time = 0.
        def sleep(dt):
            self.time += dt
        def apply(w):
            self.commands.append((self.time, w))
            return True
        def latest():
            return next(v for v in reversed(observations) if v.timestamp <= self.time)
        def front():
            return (int(self.time >= edge_at),) * 2
        return approach.run_trial(self.cfg, {'front_photo':dict(active_level=1,left_io=2,right_io=1)},
                                  latest, None, None, apply, clock=lambda:self.time, sleep=sleep,
                                  log=self.logs.append, read_platform_photo=front if edge_at else None)

    def test_motion_continues_without_false_range_or_stop_then_expires(self):
        frames = [self.frame(0),self.frame(.1)] + [self.frame(t,None) for t in (.25,.42,.58)]
        self.assertIsNone(frames[-1].distance_m)
        self.assertEqual(frames[-1].bridge_until, .1+self.options['hold_s'])
        success, _ = self.trial(frames)
        self.assertFalse(success)
        self.assertTrue(any('YOLO' in line for line in self.logs))
        during = [w for t,w in self.commands if .26 < t < .69]
        self.assertTrue(during and all(w.left < w.right < 0 for w in during))
        self.assertTrue(all(w == approach.STOP for t,w in self.commands if t >= .7))

    def test_one_car_bearing_requires_no_yolo_box_or_apriltag_for_a_block(self):
        car = dict(class_name='car', center_px=[640, 300])
        other_car = dict(car, center_px=[340, 300])
        block = dict(class_name='block', bbox_xyxy=[400, 120, 800, 480])
        tag = SimpleNamespace(tag_id=1, center_px=(500, 300),
                              corners_px=((470, 270), (530, 270), (530, 330), (470, 330)))
        frame = SimpleNamespace(shape=(600, 1000, 3))
        for index, (detections, tags, expected) in enumerate((
            ([car], [], math.degrees(math.atan2(140, 700))),
            ([car, other_car], [], None),
            ([car, block], [], None),
            ([car], [tag], None),
            ([], [], None),
        )):
            with self.subTest(detections=detections, tags=tags):
                tag_result = SimpleNamespace(detections=tags, positions=[], warnings=[])
                self.vision.pipeline = SimpleNamespace(detect=lambda frame, stamp: tag_result)
                stamp = index * .1
                with patch('fightcar.vision.block_bridge.time.monotonic', return_value=stamp):
                    record = self.vision.detect(frame, detections, stamp)
                view = approach.parse_view(record, 0)
                self.assertEqual(view.car_only_angle_deg, expected)
                self.assertEqual(view.car_status, ("single", "multiple", "block_or_tag", "block_or_tag", "empty")[index])
                self.assertEqual(record["car_count"], sum(t["class_name"] == "car" for t in detections))
                self.assertEqual(record["block_box_count"], sum(t["class_name"] == "block" for t in detections))
                self.assertIsNone(view.distance_m)

    def test_reacquire_true_tag_and_no_distance_on_bridge(self):
        self.frame(0)
        self.frame(.1)
        self.assertIsNone(self.frame(.25,None).distance_m)
        real = self.frame(.40)
        self.assertEqual(real.distance_m, .85)
        self.assertIsNone(real.bridge_until)

    def test_no_new_identity_from_box_and_no_transfer_between_instances(self):
        self.assertIsNone(self.frame(0,None).bridge_until)
        self.frame(.1)
        self.frame(.2)
        self.frame(.3,owner='instance:b:2')
        self.frame(.4,owner='instance:b:2')
        self.assertIsNone(self.frame(.5,None).bridge_until)

    def test_other_tag_and_ambiguous_boxes_invalidate_bridge(self):
        self.frame(0)
        self.frame(.1)
        self.assertIsNone(self.frame(.2,1).bridge_until)
        self.assertIsNone(self.frame(.3,None).bridge_until)
        self.frame(.4)
        self.frame(.5)
        self.assertIsNone(self.frame(.6,None,[self.box,self.box]).bridge_until)

    def test_front_edge_still_stops_during_bridge(self):
        frames = [self.frame(0), self.frame(.1), self.frame(.25,None)]
        success, reason = self.trial(frames, edge_at=.35)
        self.assertFalse(success)
        self.assertIn('出台',reason)
        self.assertEqual(self.commands[-1][1],approach.STOP)
        self.assertTrue(any('YOLO' in line for line in self.logs))

    def test_unmatched_stamp_cannot_extend_motion(self):
        frames = [self.frame(0), self.frame(.1)]
        self.frame(.2)  # this Tag frame was never delivered to the controller
        frames.append(self.frame(.3,None))
        self.trial(frames)
        self.assertFalse(any('YOLO' in line for line in self.logs))
        self.assertTrue(all(w == approach.STOP for t,w in self.commands if t >= .3))
