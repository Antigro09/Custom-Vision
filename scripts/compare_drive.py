"""Paired frozen V5/V6/V7 comparison, including an identical tracking control."""

import argparse
import json
import os
import time
from collections import defaultdict

import cv2
import numpy as np

from custom_vision.objects import _RGBTensorPacker, decode_yolo_output, letterbox
from custom_vision.robot_tracks import RobotTracks, prepare
from scripts.compare_close import fuel, new_views, paired, prior, run, stress
from scripts.compare_joint import SIZE, load_engine
from scripts.drive_data import SOURCES, challenge, motion
from scripts.joint_data import NAMES, digest
from scripts.train_drive import DEST, OLD, V5, V6, V6_DIR

PATHS = {k: v / "last.onnx" for k, v in (("v5", OLD), ("v6", V6_DIR), ("v7", DEST))}
FROZEN = {
    "v5": V5,
    "v6": V6,
    "v7": "a27f1cf7ff0040d517512943e5b28a95df61d020c00821bfb6ca372488f6a0cc",
}
REPLAY = SOURCES.parent / "joint-v7-replay"
FIRST = SOURCES.parent / "joint-v7-motion"
INTERIM = SOURCES.parent / "joint-v7-tracked"
VIDEO = SOURCES.parent / "joint-v7-final"
CONFIRM = SOURCES.parent / "joint-v7-confirm"
HOLD = SOURCES.parent / "joint-v7-challenge"


def select(rows, role):
    return [r for r in rows if r["role"] == role]


def verify_models():
    if {k: digest(p) for k, p in PATHS.items()} != FROZEN:
        raise ValueError("Use frozen comparison models")


def video(out, confirm=False):
    verify_models()
    out.mkdir(exist_ok=False, parents=True)
    cv2.setNumThreads(1)
    engines = {k: load_engine(p, NAMES, raw=True) for k, p in PATHS.items()}
    trackers = {k: RobotTracks() for k in PATHS}
    order = list(engines)
    packer = _RGBTensorPacker((SIZE, SIZE), np.float32)
    prev = None
    cost = defaultdict(list)
    records = []
    for path, entry, stamp in motion(confirm):
        frame = cv2.imread(str(path))
        padded, t = letterbox(frame, SIZE)
        batch = packer.pack(padded)
        ix = entry["index"]
        start = prev is None or ix != prev + 1
        if start:
            for tracker in trackers.values():
                tracker.reset()
        prev = ix
        r = {
            "file": os.path.relpath(path, out),
            "index": ix,
            "stamp": stamp,
            "start": start,
            "sha256": entry["sha256"],
            "role": entry.get("role", "context"),
            "group": "milstein",
            "size": [640, 308],
            "known": ["robot"] if "boxes" in entry else [],
            "truth": [
                {"label": "robot", "bbox_xyxy": b} for b in entry.get("boxes", [])
            ],
        }
        raw = {}
        for k in order:
            raw[k] = x = engines[k](batch, t)
            if not np.isfinite(x).all():
                raise ValueError("Nonfinite output")
            hits = decode_yolo_output(x, NAMES, t, 0.25, 0.45)
            r[k] = [dict(h) for h in hits]
            tracker = trackers[k]
            tick = time.perf_counter()
            weak = tracker.weak_candidates(x, t)
            r[k + "_tracks"] = tracker.update(hits, weak, stamp, (640, 308))
            cost[k].append((time.perf_counter() - tick) * 1e3)
            r[k + "_spatial"] = prepare(hits, weak, (640, 308))
        order.append(order.pop(0))
        r["same_raw"] = all(
            np.array_equal(raw["v5"][:, :5], v[:, :5]) for v in raw.values()
        )
        r["same_fuel"] = all(
            fuel(r[k + s]) == fuel(r["v5"])
            for s in ("", "_spatial", "_tracks")
            for k in PATHS
        )
        if not r["same_raw"] or not r["same_fuel"]:
            raise ValueError("FUEL changed")
        records.append(r)
    verify_models()
    names = [k + s for s in ("", "_spatial", "_tracks") for k in PATHS]
    result = {}
    for role in ("new", "old"):
        labeled = select(records, role)
        if not labeled:
            continue
        result[role] = paired(labeled, "robot", names)
        print(
            role,
            {k: (s["tp"], s["fp"], s["fn"]) for k, s in result[role]["models"].items()},
        )
    out_frames = out / "frames.json"
    out_frames.write_text(json.dumps(records, allow_nan=False))
    scores = {
        "sha256": FROZEN,
        "frames": len(records),
        "frames_sha256": digest(out_frames),
        "panels": result,
        "tracker_ms": {k: np.percentile(v, [50, 95]).tolist() for k, v in cost.items()},
    }
    (out / "scores.json").write_text(
        json.dumps(scores, indent=2, allow_nan=False) + "\n"
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "panel", choices=("replay", "challenge", "motion", "confirm", "stress")
    )
    args = parser.parse_args()
    verify_models()
    if args.panel == "replay":
        run(PATHS, REPLAY, list(prior()) + list(new_views()))
    elif args.panel == "stress":
        stress(PATHS, output=REPLAY, references=(REPLAY,))
    elif args.panel == "challenge":
        run(PATHS, HOLD, challenge())
    elif args.panel == "confirm":
        video(CONFIRM, True)
    else:
        video(VIDEO)
