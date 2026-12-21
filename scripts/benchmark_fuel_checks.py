#!/usr/bin/env python3
"""Compare the optional FUEL shape gate on synthetic negatives and user-supplied photos."""
import argparse
from collections import defaultdict
import hashlib
import json
from pathlib import Path
import sys

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts.benchmark_clusters import runtime
from scripts.evaluate_fuel import distractors


def yellow_patterns(seed=1086, repeats=20):
    """Repeated yellow patterns deliberately similar to small groups of balls."""
    rng = np.random.default_rng(seed)
    for i in range(repeats * 4):
        frame = rng.normal(65, 13, (720, 1280, 1)).clip(0, 255).astype(np.uint8).repeat(3, axis=2)
        side = int(rng.integers(8, 36))
        x, y = int(rng.integers(90, 810)), int(rng.integers(120, 390))
        step = int(side*rng.uniform(1.1, 1.85))
        kind = ("square", "number", "line", "ellipse")[i % 4]
        for j in range(6):
            for m in range(4):
                u, v = x+j*step, y+m*step
                color = (int(rng.integers(2, 55)), int(rng.integers(150, 233)), int(rng.integers(228, 256)))
                if kind == "square":
                    cv2.rectangle(frame, (u, v), (u+side, v+side), color, -1)
                elif kind == "number":
                    cv2.putText(frame, str(j+2), (u, v), cv2.FONT_HERSHEY_SIMPLEX, side/26,
                                color, max(side//6, 1), cv2.LINE_AA)
                elif kind == "line":
                    cv2.line(frame, (u, v), (u+side, v+side//2), color, max(side//4, 2), cv2.LINE_AA)
                else:
                    cv2.ellipse(frame, (u, v), (side//2, side//6), 45, 0, 360, color, -1)
        yield kind, frame


def cases(seed, images):
    for _, image in distractors():
        yield "basic_negatives", image
    yield from yellow_patterns(seed)
    if images:
        files = sorted(p for p in images.iterdir() if p.suffix.lower() in (".jpg", ".jpeg", ".png"))
        if not files:
            raise ValueError("No image files in --images")
        for path in files:
            image = cv2.imread(str(path))
            if image is None:
                raise ValueError(f"Unreadable image {path.name}")
            yield "photos", image


def check(run, detector, samples):
    counts = defaultdict(lambda: dict(frames=0, raw_members=0, raw_frames=0,
                                      kept_members=0, kept_frames=0, changed_frames=0))
    for label, image in samples:
        row = counts[label]
        row["frames"] += 1
        sizes = []
        for enabled, mode in ((False, "raw"), (True, "kept")):
            detector.check_fuel_shape = enabled
            groups = sorted(d.get("ball_count", 1) for d in run(image))
            sizes.append(groups)
            row[mode + "_members"] += sum(groups)
            row[mode + "_frames"] += int(bool(groups))
        row["changed_frames"] += int(sizes[0] != sizes[1])
    return dict(counts)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--model", type=Path, required=True, help="Raw FUEL ONNX with sibling manifest")
    cli.add_argument("--engine", type=Path, help="Matching trusted local TensorRT engine")
    cli.add_argument("--seed", type=int, default=1086)
    cli.add_argument("--images", type=Path, help="Optional original images. Counts alone cannot verify accuracy.")
    cli.add_argument("--report", type=Path)
    args = cli.parse_args()
    cv2.setNumThreads(1)
    run, detector = runtime(args.model, args.engine, 720, False, grouped=True)
    try:
        counts = check(run, detector, cases(args.seed, args.images))
        result = dict(seed=args.seed, backend=detector.backend, model_sha256=hashlib.sha256(args.model.read_bytes()).hexdigest(),
                      native_decoder=bool(detector._native_decode), counts=counts)
    finally:
        detector.close()
    text = json.dumps(result, indent=2)
    print(text)
    if args.report:
        args.report.write_text(text + "\n")


if __name__ == "__main__":
    main()
