"""Deterministic stereo room, raw image pairs. No camera or trained network."""
import math

import cv2
import numpy as np

from custom_vision.stereo import Pair

W, H = 416, 300
FX, BASE = 285., .105
ORIGIN = np.array([.24, -.13, .78])
CFG = dict(
    camera=dict(stereo=dict(baseline_m=BASE, disparity_std_px=.55, min_depth_m=.32, max_depth_m=4.)),
    robot_to_camera=dict(translation_m=ORIGIN.tolist(), rotation_rpy_deg=[0., 10., 0.]),
    calibration_data=dict(width=W, height=H, camera_matrix=[[FX, 0., W/2], [0., FX, H/2], [0., 0., 1.]]),
    pickup=dict(obstacle_height_m=.21, minimum_coverage=.35, stop_x_m=.9, half_width_m=.55,
                visual_odometry=True))
TEXTURE = np.random.default_rng(1086).integers(0, 255, (1024, 1024), np.uint8)
TEXTURE = cv2.GaussianBlur(TEXTURE, (3, 3), .65)


def render(x, y, yaw, stamp, forward_wall=2.8):
    """Independently trace rays through a pitched camera to textured wall + floor."""
    u, v = np.meshgrid(np.arange(W, dtype=float), np.arange(H, dtype=float))
    left, up = -(u-W/2)/FX, -(v-H/2)/FX
    a = math.radians(10.)
    forward = math.cos(a) + math.sin(a)*up
    vertical = -math.sin(a) + math.cos(a)*up
    c, s = math.cos(yaw), math.sin(yaw)
    rx, ry = c*forward-s*left, s*forward+c*left
    eyes = []
    for shift in (0., -BASE):
        ox = x + c*ORIGIN[0] - s*(ORIGIN[1]+shift)
        oy = y + s*ORIGIN[0] + c*(ORIGIN[1]+shift)
        z_wall = (forward_wall-ox)/rx
        z_floor = -ORIGIN[2]/np.minimum(-1e-6, vertical)
        z = np.minimum(z_floor, z_wall)
        p = oy + ry*z
        q = np.where(z_floor < z_wall, ox + rx*z, ORIGIN[2]+vertical*z)
        gray = cv2.remap(TEXTURE, (p*155+512).astype(np.float32), (q*155).astype(np.float32),
                         cv2.INTER_LINEAR, borderMode=cv2.BORDER_WRAP)
        eyes.append(cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR))
    return Pair(*eyes, stamp)
