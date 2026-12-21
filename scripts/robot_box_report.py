#!/usr/bin/env python3
"""Break down a completed pilot's fixed-threshold recall by apparent size and aspect."""

import argparse
import hashlib
import json
import os
from pathlib import Path

if __package__:
    from .audit_robot_pilot import audit
    from .evaluate_fuel import iou
    from .evaluate_robot_pilot import read_examples, score
    from .score_robot_run import MANUAL, PILOT, NmsLimit, verify_labels
else:
    from audit_robot_pilot import audit
    from evaluate_fuel import iou
    from evaluate_robot_pilot import read_examples, score
    from score_robot_run import MANUAL, PILOT, NmsLimit, verify_labels


class Recall:
    """One-to-one matching in descending confidence, consistent with evaluate_fuel."""

    def __init__(self):
        self.counts = {
            key: {"matched": 0, "boxes": 0}
            for key in ("small", "medium", "large", "wide", "middle", "tall")
        }
        self.fp = self.images = 0

    def add(self, width, height, boxes, guesses):
        self.images += 1
        free = list(range(len(boxes)))
        for guess in sorted(guesses, key=lambda p: -p["confidence"]):
            scores = [iou(guess["bbox_xyxy"], boxes[i]) for i in free]
            if scores and max(scores) >= 0.5:
                free.pop(scores.index(max(scores)))
            else:
                self.fp += 1
        for index, (x1, y1, x2, y2) in enumerate(boxes):
            w, h = x2 - x1, y2 - y1
            if not (0 < w <= 1 and 0 < h <= 1 and width > 0 and height > 0):
                raise ValueError("invalid box dimensions")
            ratio = w * width / (h * height)
            shape = (
                "wide" if ratio >= 1.35 else "tall" if ratio <= 1 / 1.35 else "middle"
            )
            size = "small" if w * h < 0.01 else "large" if w * h >= 0.15 else "medium"
            for group in (shape, size):
                self.counts[group]["boxes"] += 1
                self.counts[group]["matched"] += int(index not in free)

    def summary(self):
        return {
            "images": self.images,
            "false_positives": self.fp,
            "recall_counts": self.counts,
        }


def analyze(args):
    import cv2

    from custom_vision.fuel_data import labels

    scores = json.loads((args.final / "scores.json").read_text())
    weights = args.run / "weights" / "last.pt"
    if (
        scores["epoch"] != 16
        or scores["sha256"] != hashlib.sha256(weights.read_bytes()).hexdigest()
    ):
        raise ValueError("expected the same completed 16-epoch checkpoint")
    verify_labels(args.pilot, "manifest.json", PILOT)
    verify_labels(args.manual, "manifest.csv", MANUAL)

    audit(args.pilot)
    rows = json.loads((args.pilot / "manifest.json").read_text())
    manual = Recall()
    frames = json.loads((args.final / "manual-frames.json").read_text())
    examples = read_examples(args.manual, rows)
    for (image, boxes, _, digest), row in zip(examples, frames, strict=True):
        if row["name"] != image.name or digest != row["label_sha256"]:
            raise ValueError("wrong manual prediction record")
        h, w = cv2.imread(str(image)).shape[:2]
        manual.add(w, h, boxes, row["predictions"])

    # Test is already scored by the locked pilot. Run that same checkpoint again
    # at the manual diagnostic threshold to get per-box matches, without tuning.
    os.environ.update(
        YOLO_CONFIG_DIR=str(
            Path(__file__).resolve().parents[1] / ".cache" / "ultralytics"
        ),
        YOLO_AUTOINSTALL="false",
        YOLO_OFFLINE="true",
    )
    import torch
    import ultralytics
    from ultralytics.utils import LOGGER

    if ultralytics.__version__ != "8.4.150":
        raise ValueError("use the pinned training environment")
    torch.set_num_threads(2)
    cv2.setNumThreads(1)
    monitor = NmsLimit()
    model = ultralytics.YOLO(str(weights.resolve()))
    test = Recall()
    subset = [r for r in rows if r["split"] == "test"]
    if len(subset) != scores["test"]["images"]:
        raise ValueError("incomplete test manifest")
    for r in subset:
        stem = r["id"]
        image = args.pilot / "images" / "test" / (stem + ".jpg")
        label = args.pilot / "labels" / "test" / (stem + ".txt")
        boxes = [
            (x - w / 2, y - h / 2, x + w / 2, y + h / 2)
            for x, y, w, h in labels(label.read_text())
        ]
        LOGGER.addHandler(monitor)
        try:
            result = score([(image, boxes, None, None)], model)
        finally:
            LOGGER.removeHandler(monitor)
        if monitor.exceeded:
            raise RuntimeError("incomplete predictions")
        test.add(r["w"], r["h"], boxes, result["by_frame"][0]["predictions"])
    for name, report, count, hits in (
        ("test", test, scores["test"]["boxes"], None),
        (
            "manual",
            manual,
            scores["manual"]["tp"] + scores["manual"]["fn"],
            scores["manual"]["tp"],
        ),
    ):
        sizes = [report.counts[k] for k in ("small", "medium", "large")]
        if sum(s["boxes"] for s in sizes) != count or (
            hits is not None and sum(s["matched"] for s in sizes) != hits
        ):
            raise ValueError(f"incomplete {name} scoring")
    return {
        "sha256": scores["sha256"],
        "confidence": 0.25,
        "iou": 0.50,
        "manual": manual.summary(),
        "test": test.summary(),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("run", "pilot", "manual", "final", "output"):
        parser.add_argument("--" + key, type=Path, required=True)
    args = parser.parse_args()
    report = analyze(args)
    with args.output.open("x") as output:
        json.dump(report, output, indent=2)
    print(json.dumps(report, indent=2))
