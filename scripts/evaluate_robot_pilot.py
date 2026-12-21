#!/usr/bin/env python3
"""Fixed-threshold RGB robot diagnostic. Only use a trusted, locally trained PT file."""

import argparse
import csv
import hashlib
import json
import os
from pathlib import Path

import cv2

if __package__:
    from .evaluate_fuel import evaluate
    from .prepare_robot_pilot import fingerprint
else:
    from evaluate_fuel import evaluate
    from prepare_robot_pilot import fingerprint
from custom_vision.fuel_data import labels


def read_examples(folder, rows):
    reference = [int(r["phash"], 16) for r in rows]
    records = []
    seen = set()
    with (folder / "manifest.csv").open(newline="") as manifest:
        for r in csv.DictReader(manifest):
            path = folder / "images" / r["name"]
            if path.name != r["name"] or path.suffix != ".jpg":
                raise ValueError("invalid filename")
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            if digest != r["sha256"] or digest in seen:
                raise ValueError("unexpected or repeated image")
            seen.add(digest)
            fp = fingerprint(cv2.imread(str(path)))
            distance = min((fp ^ other).bit_count() for other in reference)
            if distance <= 7:
                raise ValueError("possible overlap with pilot")
            label = (folder / "labels" / (path.stem + ".txt")).read_bytes()
            truth = [
                (x - w / 2, y - h / 2, x + w / 2, y + h / 2)
                for x, y, w, h in labels(label.decode())
            ]
            if len(truth) != int(r["label_count"]):
                raise ValueError("unexpected label count")
            records.append((path, truth, distance, hashlib.sha256(label).hexdigest()))
    if not records:
        raise ValueError("no images")
    return records


def score(examples, model):
    results = []
    tp = fp = fn = negatives = alarmed = 0
    for path, truth, dist, label_hash in examples:
        detection = model.predict(
            str(path), imgsz=512, conf=0.25, device="cpu", verbose=False
        )[0]
        boxes = detection.boxes
        guesses = [
            {"confidence": c, "bbox_xyxy": xy}
            for c, xy in zip(boxes.conf.tolist(), boxes.xyxyn.tolist())
        ]
        a, b, c = evaluate(guesses, truth)
        tp += a
        fp += b
        fn += c
        if not truth:
            negatives += 1
            alarmed += int(b > 0)
        results.append(
            {
                "name": path.name,
                "tp": a,
                "fp": b,
                "fn": c,
                "min_phash_bits": dist,
                "label_sha256": label_hash,
                "predictions": guesses,
            }
        )
    return {
        "confidence": 0.25,
        "iou": 0.5,
        "size": 512,
        "images": len(examples),
        "tp": tp,
        "fp": fp,
        "fn": fn,
        "negatives": negatives,
        "negatives_with_detections": alarmed,
        "precision": tp / (tp + fp) if tp + fp else None,
        "recall": tp / (tp + fn) if tp + fn else None,
        "by_frame": results,
    }


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--weights", type=Path, required=True)
    p.add_argument("--pilot", type=Path, required=True)
    p.add_argument("--examples", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    args = p.parse_args()
    if not args.weights.is_file() or args.weights.suffix != ".pt":
        p.error("provide a trusted local .pt checkpoint")
    os.environ.update(
        YOLO_CONFIG_DIR=str(
            Path(__file__).resolve().parents[1] / ".cache" / "ultralytics"
        ),
        YOLO_AUTOINSTALL="false",
        YOLO_OFFLINE="true",
    )
    import torch
    import ultralytics

    torch.set_num_threads(4)
    if ultralytics.__version__ != "8.4.150":
        p.error("use the pinned training environment")
    examples = read_examples(
        args.examples, json.loads((args.pilot / "manifest.json").read_text())
    )
    model = ultralytics.YOLO(str(args.weights.resolve()))
    if model.names != {0: "robot"} or model.task != "detect":
        p.error("expected one class named robot")
    result = score(examples, model)
    result["sha256"] = hashlib.sha256(args.weights.read_bytes()).hexdigest()
    with args.output.open("x") as file:
        json.dump(result, file, indent=2)
    print({k: v for k, v in result.items() if k != "by_frame"})


if __name__ == "__main__":
    main()
