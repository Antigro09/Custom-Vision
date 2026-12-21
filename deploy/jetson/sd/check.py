"""Run in the ARM64 image readback. Only loopback is used."""
import time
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
    assert cfg["networktables"]["enabled"] == (name == "factory")
    if name == "factory":
        assert cfg["device_role"] == "jetson_objects"
        assert cfg["networktables"]["team"] == 1086
        assert cfg["networktables"]["table"] == "/CustomVision/jetson-objects"
        assert cfg["networktables"]["java_stream"]
        assert cfg["pipelines"][0]["name"] == "intake_objects"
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

# Exercise the actual factory client against an isolated server, without a robot.
from custom_vision.publisher import Publisher

cfg = load_config("config/factory.yaml")["networktables"]
topic = cfg["table"] + "/intake_objects/camera_v1"
server = ntcore.NetworkTableInstance.create()
server.startServer("/tmp/nt-objects.json", "127.0.0.1")
subscriber = server.getRawTopic(topic).subscribe("raw", b"")
publisher = Publisher(dict(cfg, server="127.0.0.1"))
try:
    for i in range(180):
        data = dict(connected=True, frame_id=i, pipeline="intake_objects", boot_id="test",
                    type="object", frame_size=[1280,720], detections=[], latency_ms=0,
                    capture_monotonic_us=time.monotonic_ns()//1000)
        publisher.publish(data)
        time.sleep(.02)
        if subscriber.get().startswith(b"CV01") and data["time_sync_valid"]:
            break
    else:
        raise RuntimeError("No clock-synchronized NT4 Java observations")
    print("JetPack NT4 loopback and synchronized Java packet passed", topic)
finally:
    publisher.close()
    subscriber.close()
    server.stopServer()
    server.destroy(server)
