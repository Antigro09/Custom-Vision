"""Track just the active blue robot in a second practice setup with foreground FUEL."""

import itertools
import json
from pathlib import Path

import cv2
import numpy as np

from custom_vision.objects import ObjectPipeline
from scripts.check_joint_runtime import config_for
from scripts.compare_close import fuel
from scripts.compare_joint import iou
from scripts.compare_occlusion import MODELS, PINS, verify_models
from scripts.joint_data import digest

FILM = Path("data/v8-lab/jranderson6364--frc-2026-portfolio2.mp4")
SHA = "2fbc5ef558ca5caf2a4ba381f40d1e0a7206297f0dda48cb75b449f7b8dc291e"
# Visible bounds, every 10 frames. Half-size annotation viewport at (120,250).
KEYS = [
    (225, 36, 297, 78),
    (222, 30, 278, 65),
    (204, 29, 256, 62),
    (183, 30, 239, 66),
    (158, 34, 220, 69),
    (157, 33, 216, 74),
    (158, 33, 216, 74),
    (158, 33, 218, 73),
    (158, 31, 219, 69),
    (147, 31, 207, 71),
    (138, 31, 201, 72),
    (128, 32, 193, 74),
    (120, 36, 192, 81),
    (97, 46, 178, 92),
    (83, 53, 161, 103),
    (68, 59, 154, 111),
    (54, 62, 145, 118),
    (47, 68, 142, 128),
    (44, 76, 142, 139),
    (39, 84, 145, 150),
    (36, 90, 150, 160),
    (42, 89, 153, 160),
    (46, 91, 155, 160),
    (55, 85, 162, 148),
    (70, 78, 162, 133),
    (78, 78, 163, 132),
]


def evaluate(path=FILM):
    if digest(path) != SHA:
        raise ValueError("Unexpected film")
    verify_models(MODELS, PINS)
    cap = cv2.VideoCapture(str(path))
    runs = {}
    ids = {k: [] for k in PINS}
    last = -1
    cv2.setNumThreads(2)
    try:
        for k, p in MODELS.items():
            runs[k] = ObjectPipeline(
                dict(config_for(p, PINS[k], False), temporal_robots=True)
            )
        for i in range(251):
            ok, im = cap.read()
            stamp = cap.get(cv2.CAP_PROP_POS_MSEC) / 1000
            if not ok or im.shape != (720, 1278, 3) or not stamp > last:
                raise ValueError("Clip or clock drift")
            last = stamp
            gt = [
                2 * np.interp(i, range(0, 251, 10), v) + d
                for v, d in zip(zip(*KEYS), (120, 250, 120, 250), strict=True)
            ]
            results = {k: run.process(im, captured=stamp) for k, run in runs.items()}
            for k, hits in results.items():
                if fuel(hits) != fuel(results["v5"]):
                    raise ValueError("FUEL drift")
                matches = [
                    d
                    for d in hits
                    if d["label"] == "robot" and iou(d["bbox_xyxy"], gt) >= 0.5
                ]
                best = max(matches, key=lambda d: d["confidence"], default={})
                ids[k].append(best.get("robot_track_id"))
    finally:
        cap.release()
        for run in runs.values():
            run.close()
    stats = {}
    for k, stream in ids.items():
        adjacent = [a != b for a, b in itertools.pairwise(stream) if a and b]
        stats[k] = {
            "observed": sum(map(bool, stream)),
            "adjacent": len(adjacent),
            "switches": sum(adjacent),
        }
    return {
        "source_sha256": SHA,
        "models": PINS,
        "frames": 251,
        "coverage": stats,
        "identical_decoded_fuel": 251,
        "scope": "One active blue robot. Parked machines outside the play area unscored. No precision estimate.",
    }


if __name__ == "__main__":
    report = evaluate()
    print(report)
    Path("docs/benchmarks/v8-practice.json").write_text(
        json.dumps(report, indent=2) + "\n"
    )
