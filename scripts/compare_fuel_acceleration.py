"""Compare forecasts using frozen single-ball observations and an independent image cue."""

import argparse
import base64
import json
import math
import os
from bisect import bisect_left
from collections import Counter
from pathlib import Path
from statistics import fmean, median

from frc_world_model.fuel_acceleration import accelerated_record
from frc_world_model.fuel_motion import HORIZONS, rank

from custom_vision.driveway.compare import (
    compare,
    freeze,
    load_clip,
    write,
    yellow_center,
)
from custom_vision.driveway.geometry import Scene
from custom_vision.driveway.session import html


def apply_forecasts(frame, tracker, t):
    """Replace just the displayed estimate. Never feed the result back into association."""
    drag = tracker.default_drag if hasattr(tracker, "default_drag") else tracker.drag
    records = [
        accelerated_record(tracker.tracks[r["id"]], t, drag) for r in frame["tracks"]
    ]
    frame["tracks"] = records
    eligible = [
        r
        for r in records
        if r["index"] is not None
        and not frame["detections"][r["index"]].get("assisted")
    ]
    frame["choices"] = {str(h): rank(eligible, (0.0, 0.0), h) for h in HORIZONS}


def along_track(velocity, target, position):
    """Signed centimeters in the prior direction. Positive means past the later observation."""
    speed = math.hypot(*velocity)
    if speed < 0.05:
        return None
    return (
        100
        * sum((x - y) * v for x, y, v in zip(position, target, velocity, strict=True))
        / speed
    )


def describe(frames, summary, directions):
    for h, row in enumerate(summary):
        pairs = []
        along = []
        for f, v in zip(frames, directions, strict=True):
            point = f["comparison"][h]
            if any(e is None for e in point["errors"]):
                continue
            pairs.append(point["errors"])
            signed = [
                along_track(v, point["target"], p)
                for p in (point["before"], f["tracks"][0]["future"][h][1:3])
            ]
            if all(x is not None for x in signed):
                point["overshoot"] = signed
                along.append(signed)
        row.update(error_statistics(pairs, along))


def error_statistics(pairs, along):
    # Sub-millimetre differences are indistinguishable with this survey.
    return {
        "paired": len(pairs),
        "means": [fmean(col) for col in zip(*pairs)],
        "medians": [median(col) for col in zip(*pairs)],
        "wins": sum(a - b > 0.1 for a, b in pairs),
        "losses": sum(b - a > 0.1 for a, b in pairs),
        "ties": sum(abs(a - b) <= 0.1 for a, b in pairs),
        "moving_direction_pairs": len(along),
        "signed_cm": [fmean(col) for col in zip(*along)],
        "mean_past_cm": [fmean(max(0, x) for x in col) for col in zip(*along)],
    }


def crossing_targets(frames, points, plane, horizon, *, through_only=True):
    """Yield unambiguous later centers in this straight-through drill only.

    The historical 1 s mask requires crossing the overlap. At short horizons,
    also allow a target wholly on the same side. Never interpolate through it.
    """
    times = [f["sourceTime"] for f in frames]
    for i, f in enumerate(frames):
        target = times[i] + horizon
        j = bisect_left(times, target)
        if (
            abs(f["offset"]) < 2
            or not 0 < j < len(times)
            or times[j] - times[j - 1] > 0.08
        ):
            continue
        through = f["offset"] <= -2 and frames[j - 1]["offset"] >= 2
        same = f["offset"] >= 2 or frames[j]["offset"] <= -2
        if not through and (through_only or not same):
            continue
        ends = [points[k] for k in (i, j - 1, j)]
        if any(len(p) != 2 or p[1][0] - p[0][0] < 60 for p in ends):
            continue
        for lane, uv in enumerate(ends[0]):
            after = [p[1 - lane if through else lane] for p in ends[1:]]
            if not all(plane.contains(p) for p in [uv, *after]):
                continue
            a, b = (plane.project(*p) for p in after)
            if math.dist(a, b) > 0.32:
                continue
            fraction = (target - times[j - 1]) / (times[j] - times[j - 1])
            q = [x + (y - x) * fraction for x, y in zip(a, b, strict=True)]
            matches = [
                tr
                for tr in f["tracks"]
                if tr["index"] is not None
                and math.dist(f["detections"][tr["index"]]["center"], uv) < 16
            ]
            if len(matches) != 1:
                continue
            tr = matches[0]
            v = tr["prior_velocity"]
            if tr["samples"] < 3 or math.hypot(*v) < 0.2:
                continue
            yield f, tr, q


def crossing_error(frames, points, plane, horizon=1.0):
    """Stress test only. Two straight-through paths with unambiguous endpoints."""
    pairs, along = [], []
    for _, tr, q in crossing_targets(frames, points, plane, horizon):
        v = tr["prior_velocity"]
        h = HORIZONS.index(horizon)
        preds = [tr["prior_future"][h][1:3], tr["future"][h][1:3]]
        pairs.append([100 * math.dist(p, q) for p in preds])
        along.append([along_track(v, q, p) for p in preds])
    return pairs, along


def final_stop(frames, points, before, *, prior_stops=None):
    """Retrospective reference only. Require a visible, settled final second."""
    times = [f["t"] for f in frames]
    j = bisect_left(times, times[-1] - 1.0)
    if (
        times[-1] - times[j] < 0.8
        or any(p is None for p in points[j:])
        or any(b - a > 0.16 for a, b in zip(times[j:], times[j + 1 :]))
    ):
        return None
    target = [median(xs) for xs in zip(*points[j:])]
    # Use a centered median only in this after-the-fact check so that a
    # single noisy contour cannot split a continuous stationary period.
    distances = [math.dist(p, target) if p is not None else math.inf for p in points]
    k = len(points) - 1
    while (
        k > 0
        and points[k - 1] is not None
        and times[k] - times[k - 1] <= 0.16
        and median(distances[max(0, k - 2) : k + 1]) <= 0.03
    ):
        k -= 1
    if k == 0 or k > j or math.dist(points[-1], target) > 0.03:
        return None
    errors = []
    # Compare up to two seconds of the last continuous approach. A new throw,
    # lost contour or reversal ends the span. Never use these points as input.
    for i in range(k - 1, -1, -1):
        if (
            times[k] - times[i] > 2.0
            or times[i + 1] - times[i] > 0.16
            or points[i] is None
            or math.dist(points[i], points[i + 1]) > 0.32
            or math.dist(points[i + 1], target) > math.dist(points[i], target) + 0.03
        ):
            break
        old = before[i]
        tracks = frames[i]["tracks"]
        if (
            not old
            or not tracks
            or old["index"] is None
            or tracks[0]["stop_xy"] is None
        ):
            continue
        vx, vy = old["vx"], old["vy"]
        speed = math.hypot(vx, vy)
        if speed < 0.2 or old["drag"] <= 0:
            continue
        if prior_stops is None:
            half = speed / (2 * old["drag"])
            prior = [old["x"] + vx * half, old["y"] + vy * half]
        else:
            prior = prior_stops[i]
            if prior is None:
                continue
        current = tracks[0]["stop_xy"]
        pair = [100 * math.dist(pos, target) for pos in (prior, current)]
        frames[i]["stop_review"] = {"target": target, "errors": pair}
        errors.append(pair)
    if not errors:
        return None
    return {
        "point": target,
        "within_3cm_s": times[k] - times[0],
        "paired": len(errors),
        "means_cm": [fmean(xs) for xs in zip(*errors)],
        "medians_cm": [median(xs) for xs in zip(*errors)],
    }


def measure(clip, survey):
    frames, plane, digest = load_clip(clip, survey)
    baseline = freeze(frames, digest)
    scene = Scene(
        plane,
        json.loads((clip / "manifest.json").read_text())["drag"]
        if clip.is_dir()
        else 0.65,
    )
    before = [f["tracks"][0] if f["tracks"] else None for f in frames]
    directions = []
    models = Counter()
    for f in frames:
        tracks = f["tracks"]
        directions.append((tracks[0]["vx"], tracks[0]["vy"]) if tracks else (0.0, 0.0))
        state = scene.update(f["t"], f["detections"])
        if tracks != state["tracks"]:
            raise ValueError("Track association changed during paired replay")
        apply_forecasts(f, scene.tracker, f["t"])
        models.update(r["model"] for r in f["tracks"])
    points = [
        yellow_center(base64.b64decode(f["jpg"], validate=True), plane) for f in frames
    ]
    summary = compare(frames, digest, baseline, points)
    describe(frames, summary, directions)
    stop = final_stop(frames, points, before)
    t0 = frames[0]["t"]
    for f in frames:
        f["t"] -= t0
    # Open on a moving, measured slowdown with a scorable 1 s forecast if available.
    paired = [
        i for i, f in enumerate(frames) if None not in f["comparison"][-1]["errors"]
    ]
    braking = [i for i in paired if frames[i]["tracks"][0]["model"] == "braking"]
    candidates = braking or paired or [0]
    first = candidates[len(candidates) // 2]
    stopping = [i for i in braking if "stop_review" in frames[i]]
    if stopping:
        first = min(
            stopping, key=lambda i: abs(frames[i]["tracks"][0]["stop_time"] - 1.0)
        )
    replay = {
        "title": "FUEL acceleration",
        "source": "Offline replay",
        "mode": "Stationary",
        "acceleration": True,
        "frames": frames,
        "comparison": summary,
        "start": first,
    }
    return replay, {
        "input_digest": digest,
        "final_stop": stop,
        "frames": len(frames),
        "models": models,
        "summary": summary,
    }


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("clip", type=Path)
    p.add_argument("--plane", type=Path)
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()
    os.umask(0o077)
    replay, results = measure(args.clip, args.plane)
    args.out.mkdir(parents=True, exist_ok=False)
    write(args.out / "comparison.json", json.dumps(results, indent=2, allow_nan=False))
    write(args.out / "Inspector.html", html(replay))
    print(json.dumps(results))


if __name__ == "__main__":
    main()
