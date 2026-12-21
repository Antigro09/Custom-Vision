"""Replay an ONNX reference through the app's object path without a camera or NT."""

from __future__ import annotations

import argparse
import json
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

from custom_vision.fuel_groups import group_fuel
from custom_vision.objects import ObjectPipeline
from scripts.compare_joint import SIZE
from scripts.joint_data import NAMES, digest


def agrees(expected, actual):
    """Require the same labels, cluster sizes, boxes and scores, regardless of order."""
    remaining = list(actual)
    if len(expected) != len(remaining):
        return False
    for a in expected:
        for i, b in enumerate(remaining):
            if (
                a["label"] == b["label"]
                and a.get("ball_count", 1) == b.get("ball_count", 1)
                and abs(a["confidence"] - b["confidence"]) <= 0.001
                and np.allclose(a["bbox_xyxy"], b["bbox_xyxy"], rtol=0, atol=0.1)
            ):
                remaining.pop(i)
                break
        else:
            return False
    return True


def config_for(path, expected, group):
    meta = json.loads(path.with_suffix(".json").read_text())
    engine = path.suffix == ".engine"
    if (
        path.suffix not in {".onnx", ".engine"}
        or meta.get("labels") != NAMES
        or meta.get("input_size") != [SIZE, SIZE]
        or meta.get("task") != "detect"
        or meta.get("output_format") != "yolov8_raw"
        or meta.get("branch") != "one_to_many_full"
        or meta.get("onnx_sha256") != expected
        or meta.get("engine_sha256" if engine else "onnx_sha256") != digest(path)
    ):
        raise ValueError(
            "Model and replay identities must match, including the engine hash for TensorRT"
        )
    return {
        "backend": "tensorrt" if engine else "opencv_onnx",
        "model_path": str(path),
        "labels": NAMES,
        "input_size": [SIZE, SIZE],
        "task": "detect",
        "output_format": "yolov8_raw",
        "confidence_threshold": 0.25,
        "iou_threshold": 0.45,
        "group_fuel": group,
        "refine_small_fuel": False,
    }


def check(folder, model, *, group=False, version="v5"):
    cv2.setNumThreads(2)
    scores = json.loads((folder / "scores.json").read_text())
    frames = folder / "frames.json"
    rows = json.loads(frames.read_text())
    if (
        not rows
        or len(rows) != scores["frames"]
        or scores["confidence"] != 0.25
        or scores["nms"] != 0.45
        or any(not r["same_raw"] or not r["same_fuel"] for r in rows)
    ):
        raise ValueError("Incomplete or incompatible reference replay")
    curve = folder / "curves.json"
    if (
        curve.exists()
        and digest(frames) != json.loads(curve.read_text())["frames_sha256"]
    ):
        raise ValueError("Reference predictions changed")
    if "frames_sha256" in scores and digest(frames) != scores["frames_sha256"]:
        raise ValueError("Reference replay changed")
    cfg = config_for(model, scores["sha256"][version], group)
    pipeline = ObjectPipeline(cfg)
    differences = []
    totals = Counter()
    try:
        for index, r in enumerate(rows):
            path = (folder / r["file"]).resolve()
            if (
                not path.is_relative_to(folder.resolve().parent)
                or digest(path) != r["sha256"]
            ):
                raise ValueError(f"Changed input at index {index}")
            im = cv2.imread(str(path))
            if im is None or list(im.shape[1::-1]) != r["size"]:
                raise ValueError(f"Invalid input at index {index}")
            expected = r[version]
            if group:
                expected = group_fuel(expected, *r["size"])
            actual = pipeline.process(im)
            if any(d["label"] not in NAMES for d in actual):
                raise ValueError("Unknown class")
            missed = []
            for name in NAMES:
                want = [e for e in expected if e["label"] == name]
                got = [e for e in actual if e["label"] == name]
                totals[name + "_reference_boxes"] += len(want)
                totals[name + "_app_boxes"] += len(got)
                if not agrees(want, got):
                    missed.append(name)
                    totals[name + "_different_frames"] += 1
            totals["clusters"] += sum(d.get("ball_count", 1) > 1 for d in actual)
            if missed:
                differences.append({"index": index, "classes": missed})
    finally:
        pipeline.close()
    return {
        "backend": cfg["backend"],
        "group_fuel": group,
        "model_sha256": digest(model),
        "reference_sha256": digest(frames),
        "frames": len(rows),
        "totals": totals,
        "matched_frames": len(rows) - len(differences),
        "different_frames": differences,
        "max_allowed_box_error_px": 0.1,
        "max_allowed_score_error": 0.001,
    }


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    p.add_argument(
        "model", type=Path, help="Detector ONNX or engine with matching export manifest"
    )
    p.add_argument("--group-fuel", action="store_true")
    p.add_argument("--version", choices=("v5", "v6", "v7", "v8"), default="v5")
    args = p.parse_args()
    result = check(args.folder, args.model, group=args.group_fuel, version=args.version)
    name = (
        "runtime-"
        + (args.version + "-" if args.version != "v5" else "")
        + result["backend"]
        + ("-grouped" if args.group_fuel else "")
        + ".json"
    )
    (args.folder / name).write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n"
    )
    print(name, result["matched_frames"], "/", result["frames"], dict(result["totals"]))
    if result["different_frames"]:
        raise SystemExit("Application outputs differ. Inspect the saved frame indices.")
