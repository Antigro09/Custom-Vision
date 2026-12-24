"""Offline before/after comparison for a stationary, one-ball camera clip."""

import argparse
import base64
import hashlib
import json
import math
import os
from bisect import bisect_left
from pathlib import Path
from statistics import fmean

import cv2
import numpy as np

from .geometry import HORIZONS, SIZE, Plane, Scene
from .session import encode, html, replay


def yellow_center(jpg, plane):
    """Second localization method for scoring only. Shares the camera and survey."""
    img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
    if img is None or img.shape != (SIZE[1], SIZE[0], 3):
        raise ValueError("Missing or mismatched camera frame")
    mask = cv2.inRange(
        cv2.cvtColor(img, cv2.COLOR_BGR2HSV), (13, 75, 65), (37, 255, 255)
    )
    points = []
    for contour in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[
        0
    ]:
        x, y, w, h = cv2.boundingRect(contour)
        uv = (x + w / 2, y + h / 2)
        if (
            25 < w < 120
            and 0.7 < w / h < 1.4
            and cv2.contourArea(contour) > 0.43 * w * h
            and plane.contains(uv)
        ):
            points.append(plane.project(*uv))
    if len(points) > 1:
        return None
    return points[0] if points else None


def reference(times, points, target):
    i = bisect_left(times, target)
    if not 0 < i < len(times):
        return None
    dt = times[i] - times[i - 1]
    a, b = points[i - 1 : i + 1]
    if dt > 0.16 or a is None or b is None or math.dist(a, b) > 0.32:
        return None
    return [x + (y - x) * (target - times[i - 1]) / dt for x, y in zip(a, b)]


def load_clip(path, survey):
    if path.is_dir():
        data, jpeg = replay(path)
        if data["incomplete"] or data["mode"] != "Stationary":
            raise ValueError("Use a complete stationary recording")
        meta = json.loads((path / "manifest.json").read_text())
        plane = Plane(meta["plane"], meta["device"])
        frames = data["frames"]
        for i, frame in enumerate(frames):
            frame["jpg"] = base64.b64encode(jpeg(i)).decode()
        drag = meta["drag"]
    else:
        if not survey:
            raise ValueError("Supply --plane for a saved stationary preview")
        config = json.loads(survey.read_text())
        plane = Plane(config, config["device"])
        frames = [json.loads(line) for line in path.read_text().splitlines()]
        drag = 0.65
    if not frames or any(f.get("pose") != [0, 0, 0] or f.get("reason") for f in frames):
        raise ValueError("Need calibrated stationary observations")
    digest = hashlib.sha256(encode([plane.data, drag]).encode())
    scene = Scene(plane, drag)
    for f in frames:
        # Freeze the original moving-origin mask independently of either rerun.
        digest.update(encode([f["t"], f["detections"], f["jpg"]]).encode())
        f["origin"] = None if path.is_dir() else moving(f["tracks"])
        f.update(scene.update(f["t"], f["detections"]))
    return frames, plane, digest.hexdigest()


def moving(tracks):
    return (
        len(tracks) == 1
        and tracks[0]["samples"] >= 3
        and math.hypot(tracks[0]["vx"], tracks[0]["vy"]) >= 0.2
    )


def forecasts(frame):
    tracks = frame["tracks"]
    if len(tracks) > 1:
        raise ValueError("Single-ball comparison only")
    if not tracks or tracks[0]["samples"] < 3:
        return None
    return [v[1:3] for v in tracks[0]["future"]]


def freeze(frames, digest):
    return {
        "digest": digest,
        "rows": [
            {
                "before": forecasts(f),
                "moving": moving(f["tracks"]) if f["origin"] is None else f["origin"],
            }
            for f in frames
        ],
    }


def compare(frames, digest, baseline, points):
    if (
        digest != baseline["digest"]
        or len(frames) != len(baseline["rows"])
        or len(points) != len(frames)
    ):
        raise ValueError(
            "Baseline and replay must use identical footage, survey and inputs"
        )
    times = [f["t"] for f in frames]
    summary = []
    for h, dt in enumerate(HORIZONS):
        pairs = []
        count = old_count = new_count = 0
        for i, (f, row) in enumerate(zip(frames, baseline["rows"])):
            before = row["before"]
            after = forecasts(f)
            q = reference(times, points, times[i] + dt) if row["moving"] else None
            errors = [
                100 * math.dist(pred[h], q) if pred and q else None
                for pred in (before, after)
            ]
            f.setdefault("comparison", []).append(
                {"before": before[h] if before else None, "target": q, "errors": errors}
            )
            if q:
                count += 1
                old_count += int(before is not None)
                new_count += int(after is not None)
                if before and after:
                    pairs.append(errors)
        summary.append(
            {
                "ms": round(dt * 1000),
                "eligible": count,
                "old": old_count,
                "new": new_count,
                "paired": len(pairs),
                "means": [fmean(col) for col in zip(*pairs)],
                "wins": sum(new < old for old, new in pairs),
            }
        )
    return summary


def write(path, text):
    with open(path, "x", opener=lambda p, flags: os.open(p, flags, 0o600)) as file:
        file.write(text)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("clip", type=Path)
    parser.add_argument("--plane", type=Path)
    opt = parser.add_mutually_exclusive_group(required=True)
    opt.add_argument("--freeze", type=Path)
    opt.add_argument("--baseline", type=Path)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    frames, plane, digest = load_clip(args.clip, args.plane)
    if args.freeze:
        write(args.freeze, encode(freeze(frames, digest)))
        return
    if not args.out:
        parser.error("Supply --out for the private comparison HTML")
    points = [
        yellow_center(base64.b64decode(f["jpg"], validate=True), plane) for f in frames
    ]
    summary = compare(frames, digest, json.loads(args.baseline.read_text()), points)
    print(json.dumps(summary, indent=2))
    start = frames[0]["t"]
    for f in frames:
        f["t"] -= start
    candidates = [
        i
        for i, f in enumerate(frames)
        if all(e is not None for e in f["comparison"][2]["errors"])
    ]
    first = candidates[len(candidates) // 2] if candidates else 0
    write(
        args.out,
        html(
            {
                "title": "FUEL motion",
                "source": "Matched replay",
                "mode": "Stationary",
                "frames": frames,
                "comparison": summary,
                "start": first,
            }
        ),
    )


if __name__ == "__main__":
    main()
