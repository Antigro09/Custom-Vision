"""Offline cross-repo contract check using a real V8 frame and synthetic disparity and timing."""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from custom_vision.objects import ObjectPipeline
from custom_vision.pickup import DepthWatch
from custom_vision.publisher import wire_packet
from custom_vision.robot_depth import attach_faces
from scripts.joint_data import digest
from scripts.stage_v8 import PIN
from scripts.turn_replay import turn


def bridge(jetson_results=None):
    from frc_world_model.traffic import TrafficShadow
    from frc_world_model.vision_inbox import VisionInbox, VisionReceipt
    from tools.benchmark_decisions import fixture_request
    from tools.traffic_replay import SOURCE, frame

    # A practice image has no stereo labels. Never treat the synthetic plane as ground truth.
    p, _, stamp = next(turn())
    image = cv2.imread(str(p))
    if jetson_results is None:
        cfg = json.loads(Path("models/bench-v8/bench-settings.json").read_text())
        if digest(Path(cfg["model_path"])) != PIN:
            raise ValueError("Wrong model")
        run = ObjectPipeline(cfg)
        try:
            hits = run.process(image, captured=stamp)
        finally:
            run.close()
    else:
        replay = json.loads((jetson_results / "turn.json").read_text())
        if (
            replay["model"] != PIN
            or replay["panel"] != "turn"
            or not replay["temporal"]
            or replay["reference"] != digest(Path("data/joint-v8-turn/frames.json"))
            or replay["rows"][0]["sha256"] != digest(p)
        ):
            raise ValueError("Jetson replay does not match the practice frame")
        hits = replay["rows"][0]["hits"]
    h, w = image.shape[:2]
    depth = DepthWatch(
        {
            "calibration_data": {
                "width": w,
                "height": h,
                "camera_matrix": [[400, 0, w / 2], [0, 400, h / 2], [0, 0, 1]],
            },
            "robot_to_camera": {
                "translation_m": [0, 0, 0.65],
                "rotation_rpy_deg": [0, 0, 0],
            },
            "pickup": {
                "obstacle_height_m": 0.16,
                "minimum_coverage": 0.3,
                "stop_x_m": 1.1,
                "half_width_m": 0.6,
            },
            "camera": {
                "stereo": {"baseline_m": 0.10, "min_depth_m": 0.45, "max_depth_m": 6}
            },
        }
    )
    plane = np.zeros((h, w), np.float32)
    plane[215:380, 35:270] = 40
    depth.regions(plane)
    attach_faces(hits, depth.candidates)
    if not any("robot_observation" in d for d in hits):
        raise ValueError("No matching detection")
    inbox = VisionInbox([SOURCE], now_ns=lambda: 100, map_capture=lambda source, t: t)
    inbox.connection(True, 1, now_ns=1)
    for seq in (1, 2):
        record = frame(seq, 900000 + seq * 50000, hits)
        record["frame_size"] = [w, h]
        payload = json.dumps(wire_packet(record), allow_nan=False)
        inbox.offer(VisionReceipt(SOURCE, payload, 10 * seq, seq, 1))
        inbox.process()
    req = fixture_request()
    entry = inbox.trace_for_request(req, traffic_source=SOURCE)["observations"][0]
    tracks = TrafficShadow(SOURCE).update(req["prediction_request"], entry)
    inbox.close()
    if len(tracks) != 1 or not np.allclose(tracks[0].face, [2.0, 2.02], atol=0.002):
        raise ValueError("Unexpected projected synthetic face")
    print(
        "Passed. V8 → synthetic disparity → coherent JSON → validated world track",
        tracks[0],
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jetson-results", type=Path)
    bridge(parser.parse_args().jetson_results)
