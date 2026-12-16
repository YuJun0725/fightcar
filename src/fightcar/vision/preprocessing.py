"""训练与板端推理共用的精确矫正、裁切映射。"""
import hashlib
import json
from pathlib import Path


class FramePreprocessor:
    """Apply the exact saved training remap, which already includes cropping."""
    def __init__(self, profile):
        import numpy as np
        profile = Path(profile)
        self.config = json.loads(profile.read_text(encoding='utf-8-sig'))
        mapping = profile.parent / self.config['mapping_file']
        if hashlib.sha256(mapping.read_bytes()).hexdigest() != self.config['mapping_sha256']:
            raise ValueError('预处理映射校验失败，请使用训练数据集附带的原映射。')
        with np.load(mapping, allow_pickle=False) as maps:
            self.map1, self.map2 = maps['map1'].copy(), maps['map2'].copy()
        self.input_size = (self.config['input_mode']['width'], self.config['input_mode']['height'])
        self.output_size = tuple(self.config['output_calibration']['image_size'])
        if (self.map1.shape != tuple(self.config['map1_shape']) or
                self.map2.shape != tuple(self.config['map2_shape']) or
                str(self.map1.dtype) != self.config['map1_dtype'] or
                str(self.map2.dtype) != self.config['map2_dtype'] or
                self.map1.shape[:2] != self.output_size[::-1]):
            raise ValueError('预处理映射形状或类型与配置不符。')

    def check_capture(self, capture):
        import cv2
        value = int(capture.get(cv2.CAP_PROP_FOURCC))
        actual = ''.join(chr((value >> (8*i)) & 255) for i in range(4)).strip('\x00 ')
        expected = self.config['input_mode']['fourcc']
        if actual.upper() != expected.upper():
            raise ValueError('训练预处理要求 {} 采集模式，当前为 {}；不能仅按分辨率套用。'.format(expected, actual or '未知'))

    def __call__(self, frame):
        import cv2
        if (frame.shape[1], frame.shape[0]) != self.input_size:
            raise ValueError('预处理要求原图 {}×{}，当前 {}×{}；不要对已裁切图片重复处理。'.format(
                *self.input_size, frame.shape[1], frame.shape[0]))
        return cv2.remap(frame, self.map1, self.map2, cv2.INTER_LINEAR,
                         borderMode=cv2.BORDER_CONSTANT, borderValue=0)


