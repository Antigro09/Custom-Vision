"""Paired synthetic AprilTag tracking stress test. No camera, network or pose truth."""
import argparse
import json
from pathlib import Path
from collections import Counter
import time

import cv2
import numpy as np

from custom_vision.apriltags import AprilTagPipeline


def scenes(count, height):
    """Same pixels for both detectors. All IDs are known, even in a substitution."""
    family = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    rng = np.random.default_rng(1086)
    for i in range(count):
        tag_id = (i * 13) % 580
        cx = int(rng.integers(108, 1172))
        cy = int(rng.integers(104, height-104))
        edge = [16, 20, 24, 28, 32, 36, 40, 48, 64, 80, 110, 150][i % 12]
        for j, kind in enumerate(('acquire', 'moving', 'moving', 'dim', 'soft', 'occluded', 'return',
                                  'substitute', 'blank', 'texture')):
            image = np.full((height, 1280), 214, np.uint8)
            expected = None
            if kind == 'texture':
                tile = rng.integers(0, 256, (48, 48), np.uint8)
                image[cy-96:cy+96, cx-96:cx+96] = cv2.resize(tile, (192, 192), interpolation=cv2.INTER_NEAREST)
            elif kind != 'blank':
                expected = tag_id + int(kind == 'substitute')
                marker = cv2.aruco.generateImageMarker(family, expected, 240)
                half = (max(44, edge) if kind in ('acquire', 'substitute') else edge) / 2.
                rad = i * 0.13 + j * .035
                c, s = np.cos(rad), np.sin(rad)
                uv = np.array([[-1, -1], [1, -1], [.96, 1], [-.91, 1]])
                dst = half * (uv @ np.array([[c,s],[-s,c]])) + [cx + j*2,cy-j]
                src = np.float32([[0,0],[239,0],[239,239],[0,239]])
                transform = cv2.getPerspectiveTransform(src, np.float32(dst))
                image = cv2.warpPerspective(marker, transform, (1280,height), borderValue=214)
                if kind == 'dim':
                    image = (image // 3 + 17).astype(np.uint8)
                if kind == 'occluded':
                    image[cy-j-2:cy-j+2,:] = 165
                image = cv2.GaussianBlur(image, (5,5), 1.5 if kind == 'soft' else .65)
            yield i, kind, expected, image


def run(count=24, height=720):
    cv2.setNumThreads(1)
    cfg = dict(mode="2d", threads=5, optimized_pupil=True, quad_decimate=2,
               max_hamming=0, min_decision_margin=30)
    ordinary = AprilTagPipeline(cfg)
    recovery = AprilTagPipeline(dict(cfg, recover_tags=True))
    stages = Counter()
    results = {"cases": count, "height": height, "source": "rendered tag36h11 sequences"}
    ms = [[], []]
    try:
        for i, kind, expected, frame in scenes(count,height):
            rows = [None, None]
            for k in (range(2) if i % 2 else (1,0)):
                start = time.perf_counter()
                detector = (ordinary, recovery)[k]
                rows[k] = detector.process(frame)
                ms[k].append((time.perf_counter()-start)*1000)
            stages["targets" if expected is not None else "blank_or_texture"] += 1
            stages["attempts"] += recovery.last_timings["recovery_attempts"]
            stages["recovered"] += recovery.last_timings["recovered_tags"]
            for name, observations in zip(("base", "retry"), rows):
                ids = [d["id"] for d in observations]
                stages[name+"_hits"] += int(expected in ids)
                stages[name+"_wrong"] += sum(x != expected for x in ids)
            stages["lost_base"] += sum(d not in rows[1] for d in rows[0])
            stages["stale"] += sum(d["id"] != expected for d in rows[1] if d not in rows[0])
    finally:
        ordinary.close()
        recovery.close()
    results.update(stages)
    results["p50_p95_ms"] = np.percentile(ms,[50,95],axis=1).T.round(3).tolist()
    print(json.dumps(results, indent=2))
    return int(bool(stages["lost_base"] or stages["stale"] or stages["retry_wrong"]))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cases", type=int, default=24)
    parser.add_argument("--height", type=int, choices=(720,800), default=720)
    parser.add_argument("--export", type=Path, help="Write the six tag36h11 targets for CameraTarget, then exit")
    parser.add_argument("--first-id", type=int, default=16, help="First of six consecutive tag IDs to export")
    args = parser.parse_args()
    if not 0 <= args.first_id <= 581:
        parser.error("The first ID must be between 0 and 581")
    if args.export:
        args.export.mkdir(parents=True, exist_ok=True)
        family = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        for index in range(args.first_id, args.first_id + 6):
            marker = cv2.aruco.generateImageMarker(family, index, 512)
            if not cv2.imwrite(str(args.export / f"tag{index}.png"), marker):
                raise OSError("Could not write test targets")
        raise SystemExit(0)
    if args.cases < 1:
        parser.error("--cases must be positive")
    raise SystemExit(run(args.cases, args.height))
