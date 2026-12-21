"""Paired exposure and blur stress for the frozen V5 replay. No training or calibration."""

from __future__ import annotations

import argparse
import json
import time
from collections import defaultdict
from pathlib import Path

import cv2
import numpy as np

from custom_vision.objects import _RGBTensorPacker, decode_yolo_output, letterbox
from scripts.compare_joint import SIZE, load_engine
from scripts.compare_mounted import same_fuel
from scripts.joint_data import NAMES, digest
from scripts.mounted_report import MODELS, ORIGINAL, paired, replay_panels
from scripts.robot_sources import FRESH, MIXED

PATHS = ("replay", "guarded-v3", "scale-v4", "balanced-v5")


def variants(frame):
    """All geometry and annotations stay fixed. Blur length is measured on the 512 canvas."""
    yield "reference", frame
    yield "brightness_60pct", cv2.convertScaleAbs(frame, alpha=0.6)
    for k in (3, 7):
        yield f"horizontal_{k}px", cv2.blur(frame, (k, 1))


def check(folder, models, v5=None):
    cv2.setNumThreads(1)
    scores = json.loads((folder / "scores.json").read_text())
    records = json.loads((folder / "frames.json").read_text())
    panels = replay_panels(scores["groups"])
    scope, count = ORIGINAL + FRESH, 269
    for panel, n in (("all_onboard", 332), ("entire", 436), ("expanded", 521)):
        if panel in panels:
            scope, count = panels[panel], n
    expected = count + 85
    engines = {}
    for name, sub in zip(MODELS, PATHS, strict=True):
        p = v5 if name == "v5" and v5 else models / sub / "last.onnx"
        if digest(p) != scores["sha256"][name]:
            raise ValueError(f"Unmatched model: {name}")
        engines[name] = load_engine(p, NAMES, raw=True)
    packer = _RGBTensorPacker((SIZE, SIZE), np.float32)
    trials = defaultdict(list)
    times = defaultdict(list)
    names = list(engines)
    for row in records:
        if row["group"] not in scope + MIXED:
            continue
        path = (folder / row["file"]).resolve()
        if (
            not path.is_relative_to(folder.resolve().parent)
            or digest(path) != row["sha256"]
        ):
            raise ValueError("Stale or unrecognized frame")
        src = cv2.imread(str(path))
        padded, t = letterbox(src, SIZE)
        if not times:
            for _ in range(6):
                for engine in engines.values():
                    engine(packer.pack(padded), t)
        for variant, image in variants(padded):
            case = {k: row[k] for k in ("group", "size", "truth", "known")}
            batch = packer.pack(image)
            raw = {}
            for name in names:
                start = time.perf_counter()
                raw[name] = engines[name](batch, t)
                hits = decode_yolo_output(raw[name], NAMES, t, 0.25, 0.45)
                times[name].append((time.perf_counter() - start) * 1000)
                case[name] = [
                    {k: d[k] for k in ("label", "bbox_xyxy", "confidence")}
                    for d in hits
                ]
                if variant == "reference" and case[name] != row[name]:
                    raise ValueError(f"Reference drift at {path.name} in {name}")
            if not same_fuel(case) or any(
                not np.array_equal(tensor[:, :5], raw["v2"][:, :5])
                for tensor in raw.values()
            ):
                raise ValueError(f"FUEL or geometry drift for {variant}")
            trials[variant].append(case)
            names.append(names.pop(0))
    if len(trials["reference"]) != expected:
        raise ValueError("Incomplete onboard or color practice replay")
    result = {
        "sha256": scores["sha256"],
        "frames_per_condition": len(trials["reference"]),
        "identical_raw_and_fuel": sum(map(len, trials.values())),
        "desktop_forward_decode_ms": {
            m: dict(
                zip(("p50", "p95"), np.percentile(v, [50, 95]).tolist(), strict=True)
            )
            for m, v in times.items()
        },
    }
    for variant, rows in trials.items():
        result[variant] = {}
        for label, subset, cls in (
            ("onboard", scope, "robot"),
            ("new", FRESH, "robot"),
            ("mixed", MIXED, "fuel"),
        ):
            results = paired([r for r in rows if r["group"] in subset], cls)
            result[variant][label] = results
            print(
                variant,
                label,
                [(m, c["tp"], c["fp"]) for m, c in results["models"].items()],
            )
    (folder / "stress.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n"
    )
    return result


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    p.add_argument("--models", type=Path, default=Path("models/joint-bench"))
    p.add_argument("--v5", type=Path, help="V5 ONNX export used to build this replay")
    args = p.parse_args()
    check(args.folder, args.models, args.v5)
