"""Review marked opposite-direction passes in a stationary two-FUEL recording.

Mark the frame nearest horizontal overlap. In this drill the balls must
pass through without bouncing or reversing. Never feed these labels to tracking.
"""

import argparse
import base64
import json
import math
import os
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

from .geometry import Plane
from .session import html, replay


def centers(jpg):
    image = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
    mask = cv2.inRange(
        cv2.cvtColor(image, cv2.COLOR_BGR2HSV), (13, 75, 65), (37, 255, 255)
    )
    points = []
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for c in contours:
        x, y, w, h = cv2.boundingRect(c)
        if 28 < w < 100 and 0.72 < w / h < 1.6 and cv2.contourArea(c) > 0.42 * w * h:
            points.append((x + w / 2, y + h / 2))
    return sorted(points)


def score_side(before, after):
    # Only direct observations count for identity. A lone reappearance is weak evidence.
    a, b = Counter(before), Counter(after)
    shared = a.keys() & b.keys()
    strong = [i for i in shared if min(a[i], b[i]) >= 2]
    if len(strong) == 1:
        return "kept"
    if shared:
        return "weak"
    return "changed" if a and b else "missing"


def assess(frames, points, plane):
    # points contain two independently localized centers, ordered by image x.
    sides = [[[], []], [[], []]]
    n = seen = coast = 0
    distances = []
    both = total = 0
    for f, uv in zip(frames, points, strict=True):
        offset = f["offset"]
        if not 2 <= abs(offset) <= 10 or len(uv) != 2 or uv[1][0] - uv[0][0] < 60:
            continue
        # Physical left-to-right ball appears on image right after the crossing.
        xy = [plane.project(*p) if plane.contains(p) else None for p in uv]
        confirmed = 0
        for j, (p, target) in enumerate(zip(uv, xy)):
            if target is None:
                continue
            n += 1
            lane = j if offset < 0 else 1 - j
            direct = [
                tr
                for tr in f["tracks"]
                if tr["index"] is not None
                and math.dist(f["detections"][tr["index"]]["center"], p) < 16
            ]
            if len(direct) == 1:
                tr = direct[0]
                sides[lane][int(offset > 0)].append(tr["id"])
                distances.append(100 * math.dist(target, (tr["x"], tr["y"])))
                seen += 1
                confirmed += 1
            elif any(
                tr["age"] > 0
                and math.dist(target, (tr["x"], tr["y"])) < 0.18
                and (
                    xy[1 - j] is None
                    or math.dist(xy[1 - j], (tr["x"], tr["y"])) >= 0.18
                )
                for tr in f["tracks"]
            ):
                coast += 1
        if None not in xy:
            total += 1
            both += int(confirmed == 2)
    return {
        "lanes": [
            {
                "status": score_side(*s),
                "before": list(dict.fromkeys(s[0])),
                "after": list(dict.fromkeys(s[1])),
            }
            for s in sides
        ],
        "seen": seen,
        "coast": coast,
        "n": n,
        "both": both,
        "total": total,
        "distances": distances,
    }


def review(path, marks):
    data, jpeg = replay(path)
    if data["incomplete"] or data["mode"] != "Stationary":
        raise ValueError("Supply a complete stationary clip")
    meta = json.loads((path / "manifest.json").read_text())
    plane = Plane(meta["plane"], meta["device"])
    raw = data["frames"]
    rate = (len(raw) - 1) / max(raw[-1]["t"], 1e-6)
    if not 19 <= rate <= 21:
        raise ValueError("Review windows are defined for a 20 Hz recording")
    report = []
    clips = []
    if not marks or marks != sorted(set(marks)):
        raise ValueError("Mark crossings in frame order")
    for frame in marks:
        k = frame - 1
        if k < 10 or k + 10 >= len(raw):
            raise ValueError("Need ten frames before and after every crossing")
        start = max(0, k - 18)
        stop = min(len(raw), k + 19)
        subset = []
        pts = []
        for i in range(start, stop):
            image = jpeg(i)
            f = {
                **raw[i],
                "offset": i - k,
                "sourceFrame": i + 1,
                "sourceTime": raw[i]["t"],
                "passIndex": len(report),
                "jpg": base64.b64encode(image).decode(),
            }
            pts.append(centers(image) if abs(i - k) <= 10 else [])
            subset.append(f)
        item = assess(subset, pts, plane)
        item.update(
            start=len(clips),
            middle=len(clips) + k - start,
            end=len(clips) + len(subset) - 1,
        )
        report.append(item)
        base = clips[-1]["t"] + 0.05 if clips else 0
        for f in subset:
            f["t"] = base + (f["sourceTime"] - raw[start]["t"])
        clips.extend(subset)
    example = next(
        (p for p in report if all(s["status"] == "kept" for s in p["lanes"])), report[0]
    )
    return {
        "title": "Two-ball crossings",
        "source": "Recorded · 20 Hz",
        "mode": "Stationary",
        "frames": clips,
        "passes": report,
        "start": example["middle"] - 4,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("clip", type=Path)
    parser.add_argument(
        "--frames",
        nargs="+",
        type=int,
        required=True,
        help="One-based crossing frames at 20 Hz",
    )
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    data = review(args.clip, args.frames)
    with open(args.out, "x", opener=lambda p, flags: os.open(p, flags, 0o600)) as out:
        out.write(html(data))
    print(json.dumps(data["passes"]))


if __name__ == "__main__":
    main()
