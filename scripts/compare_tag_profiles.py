#!/usr/bin/env python3
"""Paired native detector checks on varied synthetic images. No device or NT."""
import argparse
from collections import defaultdict
import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from custom_vision.native_apriltags import NativeAprilTagPipeline

WIDTH, HEIGHT = 800, 600
PROFILES = ((2.,5), (2.,12), (2.,24), (1.5,5), (1.5,12), (1.5,24))


def scene(index, seed, stress=False):
    """Four isolated tag36h11 markers. Change scale, light, noise, skew and rotation."""
    rng = np.random.default_rng([seed, index])
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    kind = ("clean", "dim", "grain", "far", "blur")[index%5]
    noise = {"clean":1., "dim":3., "grain":9., "far":2., "blur":3.}[kind]
    gray = np.full((HEIGHT, WIDTH), int(rng.integers(80, 186)), np.uint8)
    for _ in range(35):
        x, y = rng.integers([0, 0], [WIDTH, HEIGHT])
        cv2.rectangle(gray, (int(x), int(y)), (int(x)+40, int(y)+25), int(rng.integers(0,255)), 2)
    truths = {}
    ids = rng.choice(586, size=4, replace=False)
    for i, tag_id in enumerate(ids):
        n = int(rng.integers(13 if stress else 22, 47) if kind == "far" else rng.integers(46, 115))
        marker = cv2.aruco.generateImageMarker(dictionary, int(tag_id), 120)
        contrast = int(rng.integers(28 if stress else 55, 98) if kind == "dim" else rng.integers(130, 237))
        dark = int(rng.integers(0, 255-contrast))
        light = dark + contrast
        marker = np.where(marker, light, dark).astype(np.uint8)
        x, y = (196+400*(i%2), 155+292*(i//2))
        a = rng.uniform(-.48, .48)
        c, s = np.cos(a), np.sin(a)
        quad = np.array([[-.5,-.5],[.5,-.5],[.5,.5],[-.5,.5]]) @ [[c,s],[-s,c]]
        quad += rng.uniform(-.06,.06,(4,2))
        quad = (quad*n+[x,y]+rng.uniform(-13.,13.,(2,))).astype(np.float32)
        transform = cv2.getPerspectiveTransform(np.array([[0,0],[120,0],[120,120],[0,120]],np.float32),
                                                (quad-[x-120,y-120]).astype(np.float32))
        gray[y-120:y+120,x-120:x+120] = cv2.warpPerspective(marker, transform, (240,240), borderValue=light)
        truths[int(tag_id)] = quad.mean(axis=0)
    if kind == "blur":
        gray = cv2.GaussianBlur(gray,(7,5),1.85)
    gray = np.clip(gray.astype(float)+rng.normal(0., noise, gray.shape),0,255).astype(np.uint8)
    if stress:
        _, compressed = cv2.imencode(".jpg", gray, [cv2.IMWRITE_JPEG_QUALITY, 63])
        gray = cv2.imdecode(compressed, cv2.IMREAD_GRAYSCALE)
    return gray, truths, kind


def compare(frames, seed, profiles=PROFILES, stress=False):
    cv2.setNumThreads(1)
    stats = []
    detectors = []
    try:
        for dec, threshold in profiles:
            detectors.append(NativeAprilTagPipeline(dict(
                mode="2d", threads=1, quad_decimate=dec, max_hamming=0, min_decision_margin=30.,
                refine_edges=True, min_white_black_diff=threshold)))
            stats.append(dict(decimate=dec, contrast=threshold, hits=0, false=0, total=0,
                              by_scene=defaultdict(int), elapsed=[]))
        for i in range(-5,frames):
            gray, truths, kind = scene(i+5, seed, stress)
            # Rotate the order so no detector always runs first.
            for j in range(len(profiles)):
                k = (i+j) % len(profiles)
                start = time.perf_counter_ns()
                found = detectors[k].process(gray)
                elapsed = (time.perf_counter_ns()-start)*1.e-6
                if i < 0:
                    continue
                matched = set()
                for tag in found:
                    ident = tag["id"]
                    if ident in truths and np.linalg.norm(tag["center"]-truths[ident]) < 13.:
                        matched.add(ident)
                row = stats[k]
                row["elapsed"].append(elapsed)
                row["hits"] += len(matched)
                row["total"] += len(truths)
                row["false"] += len(found)-len(matched)
                row["by_scene"][kind] += len(matched)
        for row in stats:
            times = row.pop("elapsed")
            row["ms"] = dict(zip(("median","p95","p99","max"),np.percentile(times,[50,95,99,100]).round(4).tolist()))
        return dict(synthetic=True, scope="native 2D IDs on decoded mono pixels only", seed=seed,
                    frames=frames, stress=stress, frame_size=[WIDTH,HEIGHT], results=stats)
    finally:
        for detector in detectors:
            detector.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frames", type=int, default=200)
    parser.add_argument("--stress", action="store_true", help="Smaller, darker tags and JPEG artifacts")
    parser.add_argument("--seed", type=int, default=1086)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if not 5 <= args.frames <= 5000 or args.seed < 0:
        parser.error("use 5-5000 frames and a nonnegative seed")
    report = json.dumps(compare(args.frames, args.seed, stress=args.stress), indent=2, allow_nan=False)
    print(report)
    if args.output:
        with args.output.open("x") as out:
            out.write(report+"\n")
