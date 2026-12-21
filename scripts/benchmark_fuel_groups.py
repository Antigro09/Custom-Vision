#!/usr/bin/env python3
"""Paired Jetson FUEL benchmark on fixed numeric inputs. No cameras, network or controllers."""
import argparse
from collections import defaultdict
import hashlib
import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from scripts.benchmark_clusters import CASES, runtime, scene
from custom_vision.fuel_groups import group_fuel
from custom_vision.java_stream import encode
from custom_vision.object_geometry import ObjectGeometry
from custom_vision.overlay import annotate


def summary(rows):
    return {k: dict(p50=round(float(np.median(v)), 5), p95=round(float(np.percentile(v, 95)), 5))
            for k, v in rows.items()}


def benchmark(model, engine, height, repeat, preview_width=None):
    cv2.setNumThreads(1)
    run, detector = runtime(model, engine, height, False)
    size = (preview_width, round(height*preview_width/1280)) if preview_width else None
    # Compare the same engine and confidence threshold. Alternate which runs
    # first to minimize a warm-cache or clock bias. Timings are not additive.
    results = []
    try:
        if detector._native_decode is None:
            raise RuntimeError("Run scripts/build_fuel_decode.sh before measuring grouped decode")
        work = [(c[0], *scene(c, height)) for c in CASES]
        for _ in range(3):
            for _, image, _ in work:
                run(image)
        for name, image, truth in work:
            metrics = [defaultdict(list), defaultdict(list)]
            geometry = [ObjectGeometry({}), ObjectGeometry({})]
            for idx in range(repeat):
                outputs = {}
                for mode in (idx % 2, 1 - idx % 2):
                    detector.group_fuel = bool(mode)
                    values = metrics[mode]
                    stamp = time.perf_counter_ns()
                    detections = run(image)
                    inferred = time.perf_counter_ns()
                    outputs[mode] = detections
                    obs = geometry[mode].enrich(detections, image.shape, stamp / 1e9)
                    payload = dict(type="object", pipeline="intake_objects", connected=True,
                                   frame_size=[1280, height], frame_id=idx, boot_id="bench",
                                   packet_seq=idx, capture_monotonic_us=stamp//1000, latency_ms=0., **obs)
                    packet = encode(payload, 0, 1)
                    sent = time.perf_counter_ns()
                    annotate(image, obs["detections"], objects=obs["objects"], output_size=size)
                    drawn = time.perf_counter_ns()
                    for key in ("decode_ms", "inference_ms"):
                        values[key].append(detector.last_timings[key])
                    values["detector_ms"].append((inferred-stamp)/1e6)
                    values["geometry_and_packet_ms"].append((sent-inferred)/1e6)
                    values["overlay_ms"].append((drawn-sent)/1e6)
                    values["packet_bytes"].append(len(packet))
                    values["through_packet_ms"].append((sent-stamp)/1e6)
                    values["through_overlay_ms"].append((drawn-stamp)/1e6)
                if outputs[1] != group_fuel(outputs[0], 1280, height):
                    raise ValueError("Grouping changed membership or box geometry in " + name)
                if len(outputs[0]) != sum(d.get("ball_count", 1) for d in outputs[1]):
                    raise ValueError("Lost a detection in " + name)
            results.append(dict(scene=name, expected_balls=len(truth), detected_balls=len(outputs[0]),
                                group_sizes=[d.get("ball_count", 1) for d in outputs[1]],
                                individual=summary(metrics[0]), grouped=summary(metrics[1])))
            print(name, len(outputs[0]), "to", len(outputs[1]), "boxes", flush=True)
    finally:
        detector.close()
    return dict(synthetic=True, height=height, repeat=repeat, preview_width=preview_width,
                confidence=.5, nms_iou=.45,
                engine_sha256=hashlib.sha256(engine.read_bytes()).hexdigest(),
                model_sha256=hashlib.sha256(model.read_bytes()).hexdigest(), scenes=results)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", required=True, type=Path)
    parser.add_argument("--engine", required=True, type=Path)
    parser.add_argument("--report", required=True, type=Path)
    parser.add_argument("--height", type=int, choices=(720, 800), default=720)
    parser.add_argument("--repeat", type=int, default=40)
    parser.add_argument("--preview-width", type=int, choices=(640, 1280),
                        help="Use scaled dashboard drawing. Omit for full-resolution annotated snapshots.")
    args = parser.parse_args()
    if args.repeat < 2:
        parser.error("Need at least two repetitions")
    result = benchmark(args.model, args.engine, args.height, args.repeat, args.preview_width)
    args.report.write_text(json.dumps(result, indent=2) + "\n")
