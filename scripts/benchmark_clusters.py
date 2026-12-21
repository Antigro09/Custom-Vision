#!/usr/bin/env python3
"""Repeatable labeled stress inputs for FUEL. These are synthetic, never a field accuracy estimate."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import time

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts.evaluate_fuel import evaluate
from custom_vision.objects import ObjectPipeline, _RGBTensorPacker, decode_yolo_output, letterbox

# name, rows, columns, pitch in diameters, apparent diameter, horizontal blur
CASES = (
    ("empty", 0, 0, 1, 0, 0),
    ("single", 1, 1, 1, 206, 0),
    ("spread", 2, 4, 2.7, 103, 0),
    ("near", 3, 4, 1.035, 191, 0),
    ("sixteen", 4, 4, 1.02, 150, 0),
    ("pack", 4, 6, 1.025, 145, 0),
    ("thirtysix", 6, 6, 1.01, 107, 0),
    ("wide", 6, 8, 1.025, 102, 0),
    ("sixtyfour", 8, 8, 1.025, 80, 0),
    ("hundred", 10, 10, 1.025, 64, 0),
    ("overlap", 4, 6, .81, 151, 0),
    ("motion", 4, 6, 1.025, 145, 19),
    ("far", 4, 6, 1.025, 31, 0),
    ("mixed", 0, 0, 1.025, 96, 0),
)


def scene(case, height=720, seed=1086):
    """Shaded spheres on textured carpet. Ground truth is full projected boxes, back to front."""
    name, rows, cols, spacing, size, blur = case
    width = 1280
    rng = np.random.default_rng(seed)
    grain = rng.normal(0, 10, (height, width)).astype(np.float32)
    grain += np.linspace(65, 95, height, dtype=np.float32)[:, None]
    frame = np.clip(grain[:, :, None] + [8, 3, 0], 0, 255).astype(np.uint8)
    for x in (83, 1168):
        cv2.line(frame, (x, 0), (x - 40, height), (62, 61, 58), 2)
    truth = []
    circles = []
    groups = [(width/2, height/2, rows, cols)]
    if name == "mixed":
        groups = [(285, 255, 3, 4), (957, 497, 2, 3), (176, 556, 1, 1),
                  (587, 510, 1, 1), (726, 145, 1, 1), (1110, 175, 1, 1)]
    for mid_x, mid_y, rows, cols in groups:
        for n in range(rows * cols):
            j, i = divmod(n, cols)
            dx, dy = rng.uniform(-.014, .014, size=2)
            stagger = .23*(-1)**j if rows > 1 else 0.
            x = mid_x + size * (spacing*(i-(cols-1)/2+stagger)+dx)
            y = mid_y + size * (spacing*.902*(j-(rows-1)/2)+dy)
            r = size * rng.uniform(.484, .500)
            circles.append((x, y, r))
            truth.append([x-r, y-r, x+r, y+r])
            cv2.ellipse(frame, (round(x+.12*r), round(y+.78*r)),
                        (round(.96*r), round(.36*r)), 0, 0, 360, (33, 32, 27), -1, cv2.LINE_AA)
    for x, y, r in circles:
        x0, y0 = math.floor(x-r-1), math.floor(y-r-1)
        roi = frame[y0:math.ceil(y+r+1), x0:math.ceil(x+r+1)]
        v, u = np.ogrid[:roi.shape[0], :roi.shape[1]]
        u, v = (u + x0 - x) / r, (v + y0 - y) / r
        radius2 = u*u + v*v
        z = np.sqrt(np.maximum(0, 1-radius2))
        diffuse = np.maximum(0, .72*z - .28*u - .62*v)
        light = .48 + .65*diffuse + rng.normal(0, .018, z.shape)
        color = light[:, :, None] * [18, rng.uniform(205, 225), 245]
        color += np.maximum(0, diffuse-.88)[:, :, None] * [305, 82, 30]
        alpha = np.clip(.5 + r*(1-np.sqrt(radius2)), 0, 1)[:, :, None]
        roi[:] = np.clip(roi*(1-alpha) + color*alpha, 0, 255)
    if blur:
        frame = cv2.blur(frame, (blur, 1))
    return frame, truth


def fixtures(height=720, seed=1086, extended=False):
    """Keep the original 403-ball baseline stable. Extras test occupied and empty regions."""
    cases = [(c[0], *scene(c, height, seed)) for c in CASES]
    if not extended:
        return cases
    images = {k: (im, boxes) for k, im, boxes in cases}
    empty = images["empty"][0]
    mid = height // 2

    def composite(name, parts):
        frame, truth = empty.copy(), []
        for source, x, y, w, h in parts:
            src, boxes = images[source]
            frame[y-h:y+h, x-w:x+w] = src[mid-h:mid+h, 640-w:640+w]
            truth.extend([[x0+x-640, y0+y-mid, x1+x-640, y1+y-mid]
                          for x0, y0, x1, y1 in boxes])
        cases.append((name, frame, truth))

    composite("combo", [("single", 935, 455, 150, 130), ("far", 370, 263, 114, 79)])
    composite("twopiles", [("far", 305, 430, 114, 79), ("far", 950, 290, 114, 79)])
    decoy = empty.copy()
    cv2.rectangle(decoy, (90, 110), (320, 158), (30, 218, 239), -1)
    for y in range(4):
        for x in range(5):
            cv2.rectangle(decoy, (600+32*x, 310+32*y), (625+32*x, 335+32*y), (10, 210, 239), -1)
    cv2.putText(decoy, '1086', (860, 620), cv2.FONT_HERSHEY_SIMPLEX, 2.5, (5, 210, 240), 7, cv2.LINE_AA)
    cases.append(("decoy", decoy, []))
    for name, diameter in (("midfar", 43), ("micro", 21), ("small", 27), ("medium", 38)):
        cases.append((name, *scene((name, 4, 6, 1.02, diameter, 0), height, seed+5795)))
    return cases


def runtime(model, engine, height, portable, *, grouped=False):
    info = json.loads(model.with_suffix(".json").read_text())
    if (info["labels"] != ["fuel"] or info["task"] != "detect" or
            hashlib.sha256(model.read_bytes()).hexdigest() != info["onnx_sha256"]):
        raise ValueError("Need the matching FUEL ONNX and manifest")
    settings = {k: info[k] for k in ("labels", "task", "input_size", "output_format")}
    if engine or grouped:
        detector = ObjectPipeline(dict(settings, backend="tensorrt" if engine else "opencv_onnx",
                                       model_path=str(engine or model), group_fuel=grouped,
                                       refine_small_fuel=grouped, cuda_preprocess=bool(engine),
                                       confidence_threshold=.50),
                                  camera={"width": 1280, "height": height})
        if portable:
            detector._native_decode = None
        return detector.process, detector
    import onnxruntime as ort

    options = ort.SessionOptions()
    options.intra_op_num_threads = 4
    session = ort.InferenceSession(str(model), options, providers=["CPUExecutionProvider"])
    packer = _RGBTensorPacker(info["input_size"], np.float32)
    key = session.get_inputs()[0].name

    def reference(frame):
        padded, transform = letterbox(frame, info["input_size"])
        output = session.run(None, {key: packer.pack(padded)})[0]
        return decode_yolo_output(output, info["labels"], transform, .50, output_format=info["output_format"])
    return reference, None


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--model", type=Path, help="ONNX with matching .json manifest")
    p.add_argument("--engine", type=Path, help="Trusted local TensorRT engine")
    p.add_argument("--portable", action="store_true", help="Use reference decoder on Jetson for comparison")
    p.add_argument("--export", type=Path, help="Write plain test frames and truth for a display test")
    p.add_argument("--report", type=Path)
    p.add_argument("--extended", action="store_true", help="Also export near/far, two piles, decoy and size sweep")
    p.add_argument("--height", type=int, choices=(720, 800), default=720)
    p.add_argument("--repeat", type=int, default=10)
    p.add_argument("--seed", type=int, default=1086)
    args = p.parse_args()
    if (not args.model and (not args.export or args.engine or args.report)) or args.repeat < 1:
        p.error("Provide a model for inference or --export for fixtures, with positive --repeat")
    cv2.setNumThreads(1)
    cases = fixtures(args.height, args.seed, args.extended)
    if args.export:
        args.export.mkdir(parents=True, exist_ok=True)
        for name, frame, _ in cases:
            if not cv2.imwrite(str(args.export / (name + ".png")), frame):
                raise OSError("Could not save scene " + name)
        (args.export / "truth.json").write_text(json.dumps({k: b for k, _, b in cases}) + "\n")
    if not args.model:
        return
    run, detector = runtime(args.model, args.engine, args.height, args.portable)
    records = []
    try:
        for i in range(15):
            run(cases[i % len(cases)][1])
        for name, frame, truth in cases:
            durations = []
            components = {}
            counts = []
            for _ in range(args.repeat):
                start = time.perf_counter_ns()
                detections = run(frame)
                durations.append((time.perf_counter_ns() - start) / 1e6)
                counts.append(len(detections))
                if detector:
                    for key, value in detector.last_timings.items():
                        if key.endswith("_ms"):
                            components.setdefault(key, []).append(value)
            hits, extra, missed = evaluate(detections, truth)
            row = dict(scene=name, truth=len(truth), hits=hits, extra=extra, missed=missed,
                       min_count=min(counts), max_count=max(counts), p50_ms=float(np.median(durations)),
                       p95_ms=float(np.percentile(durations, 95)), samples_ms=durations,
                       stages_ms={k: float(np.median(v)) for k, v in components.items()},
                       boxes=[d["bbox_xyxy"] for d in detections], scores=[d["confidence"] for d in detections])
            records.append(row)
            print(f"{name:12} {hits:3}/{len(truth):3} matched  {extra:2} extra  "
                  f"p50 {row['p50_ms']:5.2f}  p95 {row['p95_ms']:5.2f} ms", flush=True)
    finally:
        if detector:
            detector.close()
    if args.report:
        report = dict(synthetic=True, extended=args.extended, height=args.height, seed=args.seed, threshold=.50, iou=.50,
                      model_sha256=hashlib.sha256(args.model.read_bytes()).hexdigest(),
                      engine_sha256=hashlib.sha256(args.engine.read_bytes()).hexdigest() if args.engine else None,
                      native_decoder=bool(detector and detector._native_decode), cases=records)
        args.report.write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
