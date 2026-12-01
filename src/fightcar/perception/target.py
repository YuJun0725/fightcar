"""相机位置转为水平坐标；原视觉结果仍保留相机 X右/Y下/Z前坐标。"""

import math


def level_position(position, pitch_deg):
    """相机正对车头、无横滚；下俯为正。原点仍在相机，仅消除俯仰。"""
    x, y, z = position
    angle = math.radians(pitch_deg)
    return x, y * math.cos(angle) + z * math.sin(angle), z * math.cos(angle) - y * math.sin(angle)
