"""用合成标签验证浏览器收到的是方块中心距离和可用于标定的原图。"""

import base64
import http.client
import json
from pathlib import Path
import sys
import threading
import time
import unittest
from unittest.mock import Mock, patch
from types import SimpleNamespace as NS

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from fightcar.vision.config import load_config
from fightcar.vision.pipeline import VisionPipeline
from fightcar.vision.web_preview import (
    CAMERA_RETRY_S, PreviewRectifier, PreviewState, STALE_S, preview_payload, preview_capture, run_camera, start_server,
)

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = np = None


@unittest.skipUnless(cv2 is not None and hasattr(cv2, "aruco"), "未安装可选视觉依赖")
class WebPreviewTests(unittest.TestCase):
    def setUp(self):
        self.config = load_config()
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        marker = cv2.aruco.generateImageMarker(dictionary, 23, 140)
        self.frame = np.full((480, 640, 3), 255, dtype=np.uint8)
        self.frame[170:310, 250:390] = marker[:, :, None]
        self.now = 1.0
        self.state = PreviewState(clock=lambda: self.now)

    def payload(self):
        vision = VisionPipeline(self.config)
        detection = vision.detect(self.frame, self.now)
        return preview_payload(self.frame, detection, self.config, vision.pose_status)

    def test_camera_calibration_and_block_offset_are_needed_for_block_distance(self):
        self.config.update(tag_size_m=None, block_center_offset_m=None)
        self.config["camera"]["calibration"] = None
        first = self.payload()
        self.assertEqual(first["tags"][0]["id"], 23)
        self.assertEqual(first["blocks"], [])

        self.config["tag_size_m"] = 0.12
        self.config["camera"]["calibration"] = {
            "image_size": [640, 480], "camera_matrix": [[700, 0, 320], [0, 700, 240], [0, 0, 1]],
            "dist_coeffs": [0] * 5,
        }
        self.assertEqual(self.payload()["blocks"], [])  # 标签表面的位置不能算方块中心。
        self.config["block_center_offset_m"] = [0, 0, -0.075]
        target, = self.payload()["blocks"]
        self.assertEqual(target["tag_ids"], (23,))
        self.assertAlmostEqual(target["distance_m"], 0.675, delta=0.015)
        self.assertAlmostEqual(target["forward_m"], 0.675, delta=0.015)

    def test_server_returns_synced_frame_and_original_then_expires_them(self):
        payload = self.payload()
        self.state.publish_targets({key: payload[key] for key in ("tags", "blocks")}, self.now)
        self.state.publish(payload, self.now, self.frame)
        server = start_server(self.state, 0)
        self.addCleanup(server.server_close)
        worker = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True)
        worker.start()
        self.addCleanup(server.shutdown)

        def get(path):
            connection = http.client.HTTPConnection("127.0.0.1", server.server_port, timeout=2)
            try:
                connection.request("GET", path)
                response = connection.getresponse()
                return response.status, dict(response.getheaders()), response.read()
            finally:
                connection.close()

        self.assertIn(b"/api/frame", get("/")[2])
        status, _, body = get("/api/frame")
        record = json.loads(body)
        self.assertEqual((status, record["seq"]), (200, 1))
        self.assertEqual(record["tags"][0]["id"], 23)
        target_status, _, target_body = get("/api/targets")
        targets = json.loads(target_body)
        self.assertEqual((target_status, targets["timestamp_s"], targets["tags"]), (200, self.now, record["tags"]))
        self.assertNotIn("jpeg", targets)
        jpeg = cv2.imdecode(np.frombuffer(base64.b64decode(record["jpeg"]), np.uint8), cv2.IMREAD_COLOR)
        self.assertEqual(jpeg.shape, self.frame.shape)
        self.assertFalse(np.array_equal(jpeg, self.frame))
        self.assertEqual(get("/api/frame?after=1")[0], 204)
        status, headers, data = get("/raw.png")
        self.assertEqual(status, 200)
        self.assertIn("attachment", headers["Content-Disposition"])
        self.assertNotEqual(headers["Content-Disposition"], get("/raw.png")[1]["Content-Disposition"])
        named_path = "/raw/checkerboard-20261121-001.png"
        named_status, named_headers, named_png = get(named_path)
        self.assertEqual(named_status, 200)
        self.assertEqual(named_headers["Content-Disposition"], 'attachment; filename="checkerboard-20261121-001.png"')
        self.assertEqual(named_png, data)
        self.assertEqual(get("/raw/other.png")[0], 404)
        png = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        np.testing.assert_array_equal(png, self.frame)
        self.now += STALE_S + 0.1
        self.assertEqual(json.loads(get("/api/frame?after=1")[2])["state"], "stale")
        self.assertEqual(json.loads(get("/api/targets")[2])["state"], "stale")
        self.assertEqual(get("/raw.png")[0], 503)

    def test_preview_reopens_camera_after_read_and_open_failure(self):
        self.config["camera"]["source"] = 0
        state = PreviewState()
        stopping = threading.Event()
        original_publish = state.publish
        first = Mock()
        first.read.side_effect = [(True, self.frame), (False, None)]
        unavailable = Mock()
        unavailable.isOpened.return_value = False
        recovered = Mock()
        def read_recovered():
            time.sleep(.005)
            return True,self.frame
        recovered.read.side_effect = read_recovered
        original_wait=stopping.wait
        retries=[]

        def publish(payload, stamp, original):
            original_publish(payload, stamp, original)
            if state.seq == 2:
                stopping.set()

        def check_retry(delay):
            if delay != CAMERA_RETRY_S:
                return original_wait(delay)
            retries.append(delay)
            self.assertEqual(delay, CAMERA_RETRY_S)
            self.assertEqual(json.loads(state.read(state.seq))["state"], "reconnecting")
            self.assertEqual(json.loads(state.read_targets())["state"], "reconnecting")
            self.assertIsNone(state.raw())

        with patch.object(cv2, "VideoCapture", side_effect=[first, unavailable, recovered]) as factory:
            with patch.object(stopping, "wait", side_effect=check_retry) as wait:
                with patch.object(state, "publish", side_effect=publish):
                    run_camera(self.config, 6, state, stopping)

        self.assertEqual(factory.call_count, 3)
        self.assertEqual(len(retries), 2)
        for capture in (first, unavailable, recovered):
            capture.release.assert_called_once()
        record = json.loads(state.read(1))
        self.assertEqual((record["state"], record["seq"], record["tags"][0]["id"]), ("live", 2, 23))
        self.assertEqual(record["undistorted"], self.config["camera"]["calibration"] is not None)
        self.assertIsNotNone(state.raw())

    def test_rectified_preview_keeps_original_pixels_and_pose_observations(self):
        calibration = {
            "image_size": [640, 480], "camera_matrix": [[485, 0, 320], [0, 485, 240], [0, 0, 1]],
            "dist_coeffs": [-0.40, 0.25, 0.0, 0.0, -0.12],
        }
        self.config["camera"]["calibration"] = calibration
        self.config.update(tag_size_m=0.075, block_center_offset_m=[0, 0, -0.075])
        pipeline = VisionPipeline(self.config)
        source = self.frame.copy()
        result = pipeline.detect(self.frame, self.now)
        raw = preview_payload(self.frame, result, self.config, pipeline.pose_status)
        rectifier = PreviewRectifier(calibration)
        corrected = preview_payload(self.frame, result, self.config, pipeline.pose_status, rectifier=rectifier)
        _, detections = rectifier.apply(self.frame, result.detections)
        self.assertNotEqual(detections[0].corners_px, result.detections[0].corners_px)
        self.assertEqual(detections[0].pose, result.detections[0].pose)
        self.assertFalse(raw["undistorted"])
        self.assertTrue(corrected["undistorted"])
        self.assertNotEqual(raw["jpeg"], corrected["jpeg"])
        self.assertEqual((raw["tags"], raw["blocks"]), (corrected["tags"], corrected["blocks"]))
        self.assertEqual(corrected["image_size"], raw["image_size"])
        np.testing.assert_array_equal(source, self.frame)

    def test_preview_ends_when_video_file_is_finished(self):
        self.config["camera"]["source"] = "recorded.avi"
        capture = Mock()
        capture.read.return_value = (False, None)
        with patch.object(cv2, "VideoCapture", return_value=capture) as factory, patch("sys.stderr"):
            run_camera(self.config, 6, self.state, threading.Event())
        factory.assert_called_once_with("recorded.avi")
        capture.release.assert_called_once()
        self.assertEqual(json.loads(self.state.read(0))["state"], "error")

    def test_capture_advances_during_detection_and_processing_takes_newest(self):
        stopping=threading.Event();detecting=threading.Event();advanced=threading.Event()
        processed=[];published=[];thread_ids=[]
        class Device:
            index=0
            def isOpened(self):return True
            def set(self,*args):pass
            def read(self):
                thread_ids.append(threading.get_ident());self.index+=1
                if self.index==2:self.assert_event(detecting)
                if self.index==4:
                    advanced.set();self.assert_event(stopping);return False,None
                return True,np.full((8,8,3),self.index,dtype=np.uint8)
            def assert_event(self,event):
                if not event.wait(2):raise RuntimeError('test event timeout')
            def release(self):thread_ids.append(threading.get_ident())
        def detect(frame,timestamp_s):
            processed.append(int(frame[0,0,0]))
            if len(processed)==1:
                detecting.set();self.assertTrue(advanced.wait(2))
            return NS(positions=[],detections=[],warnings=[])
        state=PreviewState()
        def publish(targets,stamp):
            published.append((dict(targets),stamp))
            if len(published)==2:stopping.set()
        pipeline=NS(detect=detect,pose_status='ready')
        with patch.object(cv2,'VideoCapture',return_value=Device()), patch.object(state,'publish_targets',side_effect=publish):
            with patch('fightcar.vision.web_preview.preview_payload',return_value={}):
                try:preview_capture(cv2,pipeline,self.config,6,state,stopping,None)
                finally:stopping.set()
        self.assertEqual(processed,[1,3])
        self.assertEqual(published[-1][0]['skipped_frames'],1)
        self.assertEqual(len(set(thread_ids)),1)
        self.assertNotEqual(thread_ids[0],threading.get_ident())


if __name__ == "__main__":
    unittest.main()
