"""YOLO26 end-to-end ONNX detection; no torch, camera or motor imports."""
import ast
from pathlib import Path
import time

import cv2
import numpy as np
import onnxruntime as ort


class CarDetector:
    def __init__(self, model, confidence=.25, threads=4, include_blocks=False):
        if not 0 < confidence <= 1 or not 1 <= threads <= 8:
            raise ValueError('Invalid confidence or CPU thread count')
        options = ort.SessionOptions()
        options.intra_op_num_threads = threads
        options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(str(Path(model)), sess_options=options,
                                            providers=['CPUExecutionProvider'])
        self.input = self.session.get_inputs()[0]
        if self.input.shape != [1, 3, 640, 640]:
            raise ValueError('Expected float32 ONNX input [1,3,640,640]')
        metadata = self.session.get_modelmeta().custom_metadata_map
        if metadata.get('end2end', '').lower() != 'true':
            raise ValueError('Expected YOLO26 end-to-end model output, not a raw detection head')
        self.names = ast.literal_eval(metadata.get('names', '{}'))
        if self.names not in ({0: 'car'}, {0: 'car', 1: 'block'}):
            raise ValueError('Expected car or car/block class mapping')
        self.include_blocks = include_blocks
        self.confidence = confidence

    def detect(self, frame):
        started = time.monotonic()
        height, width = frame.shape[:2]
        ratio = min(640/width, 640/height)
        resized_width, resized_height = round(width*ratio), round(height*ratio)
        pad_x, pad_y = (640-resized_width)/2, (640-resized_height)/2
        left, top = round(pad_x-.1), round(pad_y-.1)
        image = cv2.copyMakeBorder(cv2.resize(frame, (resized_width, resized_height)),
                                  top, round(pad_y+.1), left, round(pad_x+.1),
                                  cv2.BORDER_CONSTANT, value=(114, 114, 114))
        tensor = np.ascontiguousarray(image[:, :, ::-1].transpose(2, 0, 1)[None], dtype=np.float32)/255
        predictions = self.session.run(None, {self.input.name: tensor})[0]
        if predictions.ndim != 3 or predictions.shape[0] != 1 or predictions.shape[2] != 6:
            raise ValueError('Expected ONNX output [1,N,6] with xyxy, score, class')
        if not np.isfinite(predictions).all():
            raise ValueError('Non-finite model output')
        targets = []
        for x1, y1, x2, y2, score, class_id in predictions[0]:
            class_id = int(class_id)
            if score < self.confidence or class_id not in self.names:
                continue
            if class_id != 0 and not self.include_blocks:
                continue
            box = np.array([(x1-left)/ratio, (y1-top)/ratio,
                            (x2-left)/ratio, (y2-top)/ratio])
            box[[0, 2]] = np.clip(box[[0, 2]], 0, width)
            box[[1, 3]] = np.clip(box[[1, 3]], 0, height)
            if box[2] <= box[0] or box[3] <= box[1]:
                continue
            targets.append({'class_id': class_id, 'class_name': self.names[class_id], 'confidence': float(score),
                            'bbox_xyxy': box.tolist(),
                            'center_px': [float((box[0]+box[2])/2), float((box[1]+box[3])/2)]})
        return targets, (time.monotonic()-started)*1000


def annotate(frame, targets):
    image = frame.copy()
    for target in targets:
        color = (0, 220, 50) if target['class_name'] == 'car' else (0, 170, 255)
        x1, y1, x2, y2 = (round(v) for v in target['bbox_xyxy'])
        cv2.rectangle(image, (x1, y1), (x2, y2), color, 2)
        cv2.putText(image, '{} {:.2f}'.format(target['class_name'], target['confidence']),
                    (x1, max(20, y1-6)), cv2.FONT_HERSHEY_SIMPLEX, .65, color, 2)
    return image
