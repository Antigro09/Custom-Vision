"""Describe robot precision vs recall on a completed replay. Never change deployment settings."""

from __future__ import annotations

import argparse
import json
from collections import Counter, defaultdict
from pathlib import Path

import cv2
import numpy as np

from custom_vision.objects import _RGBTensorPacker, decode_yolo_output, letterbox
from scripts.compare_joint import SIZE, assignments, load_engine
from scripts.joint_data import NAMES, digest
from scripts.mounted_report import MODELS, replay_panels
from scripts.stress_mounted import PATHS

MIN_SCORE = 0.01
TARGET_PRECISION = 0.75


def curve(bins, labels):
    """Group exact score ties. A threshold must accept or reject a tie as a whole."""
    points = []
    matched = predicted = 0
    if labels <= 0:
        raise ValueError("A precision-recall curve requires labeled robots")
    for cutoff, (tp, fp) in sorted(bins.items(), reverse=True):
        matched += tp
        predicted += tp + fp
        if predicted and matched <= labels:
            points.append(
                {
                    "cutoff": cutoff,
                    "matched": matched,
                    "extra": predicted - matched,
                    "precision": matched / predicted,
                    "recall": matched / labels,
                }
            )
        else:
            raise ValueError("Inconsistent matched box count")
    # Interpolated area under precision envelope at all recall increments.
    area, best, last = 0.0, 0.0, 0.0
    for p in reversed(points):
        best = max(best, p["precision"])
        p["envelope"] = best
    for p in points:
        area += (p["recall"] - last) * p["envelope"]
        last = p["recall"]

    def best_point(candidates):
        return max(candidates, key=lambda p: (p["matched"], -p["extra"]), default=None)

    return {
        "labels": labels,
        "area_from_0_01": area,
        "at_75pct_precision": best_point(
            p for p in points if p["precision"] >= TARGET_PRECISION
        ),
        "at_0_25": next((p for p in reversed(points) if p["cutoff"] >= 0.25), None),
        "points": points,
    }


def score_frames(records, folder, engines, panels):
    cv2.setNumThreads(1)
    packer = _RGBTensorPacker((SIZE, SIZE), np.float32)
    stats = {key: {m: defaultdict(lambda: [0, 0]) for m in engines} for key in panels}
    nlabels = Counter()
    nframes = Counter()
    for r in records:
        keep = [k for k, groups in panels.items() if r["group"] in groups]
        if not keep:
            continue
        path = (folder / r["file"]).resolve()
        if (
            "robot" not in r["known"]
            or not path.is_relative_to(folder.resolve().parent)
            or digest(path) != r["sha256"]
        ):
            raise ValueError(
                f"Missing image, changed image or incomplete coverage: {path}"
            )
        truth = [u["bbox_xyxy"] for u in r["truth"] if u["label"] == "robot"]
        padded, t = letterbox(cv2.imread(str(path)), SIZE)
        batch = packer.pack(padded)
        for k in keep:
            nlabels[k] += len(truth)
            nframes[k] += 1
        for m, engine in engines.items():
            raw = engine(batch, t)
            if not np.isfinite(raw).all():
                raise ValueError("Non-finite prediction")
            # All classes still compete for each anchor. Only robot hits enter
            # this sweep. FUEL remains at its own threshold in the main test.
            hits = [
                h
                for h in decode_yolo_output(raw, NAMES, t, MIN_SCORE, 0.45)
                if h["label"] == "robot"
            ]
            saved = [
                (h["confidence"], tuple(h["bbox_xyxy"]))
                for h in r[m]
                if h["label"] == "robot"
            ]
            here = [
                (h["confidence"], tuple(h["bbox_xyxy"]))
                for h in hits
                if h["confidence"] >= 0.25
            ]
            if saved != here:
                raise ValueError(f"Operating point changed for {m} on {path}")
            for h, index in assignments(truth, hits):
                for k in keep:
                    stats[k][m][h["confidence"]][int(index is None)] += 1
    return {
        k: {
            "frames": nframes[k],
            "models": {m: curve(bins, nlabels[k]) for m, bins in table.items()},
        }
        for k, table in stats.items()
    }


def check(folder, models, v5=None):
    scores = json.loads((folder / "scores.json").read_text())
    records = json.loads((folder / "frames.json").read_text())
    engines = {}
    for m, n in zip(MODELS, PATHS, strict=True):
        path = v5 if m == "v5" and v5 else models / n / "last.onnx"
        if digest(path) != scores["sha256"][m]:
            raise ValueError("Wrong model for this replay")
        engines[m] = load_engine(path, NAMES, raw=True)
    subset = {
        k: v
        for k, v in replay_panels(scores["groups"]).items()
        if k
        in (
            "original",
            "new",
            "combined",
            "audit",
            "five_matches",
            "all_onboard",
            "confirmation",
            "nine_matches",
            "entire",
            "replication",
            "post_calibration",
            "fourteen_matches",
            "expanded",
        )
    }
    panels = score_frames(records, folder, engines, subset)
    summary = json.loads((folder / "comparison.json").read_text())
    for k, panel in panels.items():
        for m, res in panel["models"].items():
            expected = summary["panels"][k]["robot"]["models"][m]
            point = res["at_0_25"] or {"matched": 0, "extra": 0}
            if (panel["frames"], res["labels"], point["matched"], point["extra"]) != (
                expected["frames"],
                expected["tp"] + expected["fn"],
                expected["tp"],
                expected["fp"],
            ):
                raise ValueError(f"Reference counts changed in {k} {m}")
            print(k, m, round(res["area_from_0_01"], 4), res["at_75pct_precision"])
    (folder / "curves.json").write_text(
        json.dumps(
            {
                "sha256": scores["sha256"],
                "frames_sha256": digest(folder / "frames.json"),
                "minimum": MIN_SCORE,
                "iou": 0.5,
                "panels": panels,
            },
            allow_nan=False,
        )
        + "\n"
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    p.add_argument("--models", type=Path, default=Path("models/joint-bench"))
    p.add_argument("--v5", type=Path, help="V5 ONNX export used to build this replay")
    a = p.parse_args()
    check(a.folder, a.models, a.v5)
