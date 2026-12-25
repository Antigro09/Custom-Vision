"""Audit the practice observation gate on complete stationary-camera clips offline.

Reads saved boxes and compressed frames. No model inference, camera, NT client
or robot connection. Observation counts do not measure detector accuracy.
"""

import argparse
import json
from collections import Counter
from copy import copy
from pathlib import Path

import cv2
import numpy as np

from custom_vision.driveway.geometry import Plane
from custom_vision.driveway.mono import BallEvidence, packet
from custom_vision.driveway.session import replay


def check(path):
    path = Path(path)
    clip, jpeg = replay(path)
    if clip["incomplete"] or clip["mode"] != "Stationary":
        raise ValueError("Need a complete clip with stationary camera and surveyed plane")
    meta = json.loads((path / "manifest.json").read_text())
    if not meta.get("plane"):
        raise ValueError("Missing survey")
    plane = Plane(meta["plane"], meta["device"])
    evidence = BallEvidence()
    totals = Counter()
    reasons = Counter()
    for i, row in enumerate(clip["frames"]):
        totals["frames"] += 1
        stamp = round(row["t"] * 1e6) + 1
        frame = cv2.imdecode(np.frombuffer(jpeg(i), np.uint8), cv2.IMREAD_COLOR)
        if frame is None or frame.shape != (720, 1280, 3):
            raise ValueError(f"Invalid image at frame {i}")
        dets = row["detections"]
        candidates = [j for j, d in enumerate(dets)
                      if d["label"] == "robot" and d["confidence"] >= .25]
        # Each update replaces its history. Replay all variants from the
        # same pre-frame evidence, including an existing four-frame lock.
        prior = copy(evidence) if candidates else None
        result = packet(plane, 1, stamp, dets, row["tracks"], frame, evidence)
        if not candidates:
            continue
        totals["conflicts"] += 1
        if any(dets[j]["confidence"] >= .50 for j in candidates):
            totals["confirmed"] += 1
            if result:
                raise AssertionError(f"Confirmed robot accepted at frame {i}")
        if len(result) > 3:
            totals["accepted"] += 1
        else:
            reasons[evidence.reason or "no usable target"] += 1
        # Repeat each conflict at the reporting boundary and as a separate
        # object. Preserve the observed sequence for the next real image.
        for change in (dict(confidence=.50), dict(bbox_xyxy=[1, 1, 80, 80])):
            alternate = [dict(d, **change) if j in candidates else d
                         for j, d in enumerate(dets)]
            if packet(plane, 1, stamp, alternate, row["tracks"], frame, copy(prior)):
                raise AssertionError(f"Counterfactual guard failed at frame {i}")
            totals["guard_checks"] += 1
    return dict(totals), dict(reasons)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("clips", nargs="+", type=Path)
    args = parser.parse_args()
    for path in args.clips:
        totals, reasons = check(path)
        print(json.dumps({"clip": path.name, "counts": totals, "held": reasons}, sort_keys=True))


if __name__ == "__main__":
    main()
