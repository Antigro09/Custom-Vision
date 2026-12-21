"""Offline CPU benchmark, including the calibrated 3D solve. Never opens USB or NT."""
import argparse
import hashlib
import json
import time
from pathlib import Path

import cv2
import numpy as np

from custom_vision.app import make_detector
from custom_vision.config import load_config
from scripts.demo_apriltags import fixture


def scenes(gray):
    yield "blank", np.full_like(gray, 200)
    single = gray.copy()
    single[:, 540:] = 200
    yield "one", single
    yield "three", gray
    rng = np.random.default_rng(1086)
    noisy = np.clip(gray.astype(np.int16) + rng.integers(-18, 19, gray.shape, dtype=np.int16), 0, 255)
    yield "noisy", noisy.astype(np.uint8)
    six = gray.copy()
    for col, ident in enumerate((2, 5, 9)):
        left = col * 430 + 130
        six[500:600, left:left+100] = cv2.aruco.generateImageMarker(
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), ident, 100)
    yield "six", six


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--threads", type=int, default=4)
    parser.add_argument("--frames", type=int, default=100)
    parser.add_argument("--results", type=Path)
    args = parser.parse_args()
    if min(args.frames, args.threads) < 1:
        parser.error("frames and threads must be positive")
    cfg = load_config(Path(__file__).resolve().parents[1]/"config/orange-pi-tags.yaml")
    image, calibration, layout = fixture()
    p = cfg["pipelines"][0]
    p["settings"]["threads"] = args.threads
    p["calibration_data"] = calibration
    cfg["field_layout_data"] = layout
    cam = make_detector(p, cfg)
    results = {}
    try:
        for name, frame in scenes(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)):
            samples = []
            for i in range(-20, args.frames):
                start = time.perf_counter_ns()
                tags = cam.process(frame)
                loc = cam.localization.enrich(tags, frame.shape)
                if i >= 0:
                    samples.append((time.perf_counter_ns() - start) / 1e6)
                if len(tags) != dict(blank=0, one=1, three=3, noisy=3, six=6)[name]:
                    raise RuntimeError(f"{name} detection failed")
                if name in ("three", "noisy", "six") and not loc["localization"]["valid"]:
                    raise RuntimeError(f"{name} localization failed")
            # Wall-clock telemetry is intentionally excluded from result parity.
            localization = loc["localization"]
            localization.get("single_tag_fallback", {}).pop("pose_ms", None)
            results[name] = dict(tags=tags, localization=localization)
            signature = hashlib.sha256(json.dumps(results[name], sort_keys=True).encode()).hexdigest()
            print(name, signature[:12], "median/p95 ms", *np.round(np.percentile(samples, [50,95]), 3))
        if args.results:
            args.results.write_text(json.dumps(results, sort_keys=True))
    finally:
        cam.close()


if __name__ == "__main__":
    main()
