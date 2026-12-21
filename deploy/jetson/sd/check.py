"""Run in the ARM64 image readback. No camera, network, or GPU required."""
import ctypes
from pathlib import Path
import cv2
import numpy as np
import ntcore
import tensorrt
from custom_vision.config import load_config
from custom_vision.app import make_detector
from custom_vision import _mjpeg_decode, _fuel_decode
from custom_vision.nt_clock import NtClockAdapter

ctypes.CDLL("build/cuda_preprocess.so")
assert NtClockAdapter(ntcore).supported
assert tensorrt.__version__.startswith("10.")
for name in ("factory","tags","mono-720","mono-800","color-720","color-800","both-trt","fuel-trt"):
    cfg = load_config(Path("config")/(name+".yaml"))
    assert not cfg["networktables"]["enabled"]
    assert cfg["dashboard"]["host"] == "127.0.0.1"
    for p in cfg["pipelines"]:
        if p["type"] == "object":
            assert p["settings"]["model_path"] == "/var/lib/custom-vision/best.engine"
            assert p["settings"]["cuda_preprocess"] and p["settings"]["group_fuel"]
            continue
        detector = make_detector(p,cfg)
        gray = np.full((p["camera"]["height"],1280),255,np.uint8)
        family = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        gray[240:420,400:580] = cv2.aruco.generateImageMarker(family, 16, 180)
        tags = detector.process(gray)
        assert [t["id"] for t in tags] == [16] and not tags[0]["pose_valid"]
        if hasattr(detector, "close"):
            detector.close()
print("Offline JetPack app, CUDA library, NT, TensorRT imports, camera profiles and Pupil checks passed")
