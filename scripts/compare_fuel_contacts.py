"""Compare the release estimator and interaction tracker on private, stationary V8 clips."""

import argparse
import base64
import json
import math
import os
from bisect import bisect_left
from pathlib import Path
from statistics import fmean

import cv2
import numpy as np
from frc_world_model.fuel_contact import ContactTracker, Surface
from frc_world_model.fuel_forecast import forecast_record
from frc_world_model.fuel_motion import HORIZONS

from custom_vision.driveway.compare import write
from custom_vision.driveway.geometry import Plane, Scene
from custom_vision.driveway.session import html, replay
from scripts.compare_fuel_forecasts import summarize
from scripts.joint_data import digest


def _label(path, index, frame, plane):
    """After replay only. Require an unambiguous observed box close to the annotated path."""
    if path and not path[0][0] <= index <= path[-1][0]:
        return None
    if path:
        steps, xs, ys = zip(*path, strict=True)
        center = (np.interp(index, steps, xs), np.interp(index, steps, ys))
    matched = []
    for i, d in enumerate(frame["detections"]):
        if not path or math.dist(d["center"], center) < 24:
            hit = plane.hit(i, d)
            if hit:
                matched.append((i, (hit.x, hit.y)))
    return matched[0] if len(matched) == 1 else None


def _silhouettes(jpg, plane):
    image = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
    mask = cv2.inRange(
        cv2.cvtColor(image, cv2.COLOR_BGR2HSV), (13, 75, 65), (37, 255, 255)
    )
    mask = cv2.morphologyEx(
        mask, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
    )
    pts = []
    for c in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        x, y, w, h = cv2.boundingRect(c)
        uv = x + w / 2, y + h / 2
        if (
            min(w, h) > 25
            and 0.75 < w / h < 1.33
            and cv2.contourArea(c) > 0.52 * w * h
            and plane.contains(uv)
        ):
            pts.append((uv, plane.project(*uv)))
    return pts


def _pair(f, old, new):
    # Compare the same observed box at this instant even when the IDs disagree.
    before = {r["index"]: r for r in old if r["index"] is not None}
    for tr in new:
        prior = before.get(tr["index"])
        tr["prior_velocity"] = [prior["vx"], prior["vy"]] if prior else [0.0, 0.0]
        tr["prior_acceleration"] = prior["acceleration"] if prior else None
        tr["prior_id"] = prior["id"] if prior else None
        tr["prior_xy"] = [prior["x"], prior["y"]] if prior else None
        tr["comparison"] = [
            {
                "before": prior["future"][h][1:3] if prior else None,
                "target": None,
                "errors": [None, None],
                "overshoot": None,
            }
            for h in range(len(HORIZONS))
        ]
    f.update(tracks=new, eligible=[0] * len(HORIZONS), choices={})


def _event(raw, jpeg, meta, number, mark, paths, surface, images):
    plane = Plane(meta["plane"], meta["device"])
    baseline = Scene(plane, meta["drag"])
    revised = Scene(plane, meta["drag"])
    revised.tracker = ContactTracker(meta["drag"], surface)
    start = mark - 32
    if start < 0 or mark + 22 >= len(raw):
        raise ValueError("Event outside recording")
    frames = []
    # Fixed warmup, then both trackers receive exactly the same saved detections.
    for i in range(start, mark + 23):
        t = raw[i]["t"]
        dets = raw[i]["detections"]
        state = baseline.update(t, dets)
        old = [
            forecast_record(baseline.tracker.tracks[r["id"]], t, meta["drag"])
            for r in state["tracks"]
        ]
        f = revised.update(t, dets)
        f.update(
            sourceTime=t,
            t=t - raw[start]["t"],
            sourceFrame=i + 1,
            offset=i - mark,
            segment=number,
            passNumber=number,
            link="off",
            detections=dets,
        )
        _pair(f, old, f["tracks"])
        frames.append(f)
    times = [f["sourceTime"] for f in frames]
    metrics = {"paths": [], "velocity": [], "alerts": [], "visible": []}
    for j, f in enumerate(frames):
        if images:
            f["jpg"] = base64.b64encode(jpeg(start + j)).decode()
        for r in f["tracks"]:
            if "contact" in r and r["id"] < r["contact"][1]:
                metrics["alerts"].append([f["offset"], r["contact"][0]])
    silhouettes = {}
    for path in paths or [[]]:
        labels = [_label(path, start + j, f, plane) for j, f in enumerate(frames)]
        ids = [[], []]
        for j, row in enumerate(labels):
            if row is None:
                continue
            idx, _ = row
            f = frames[j]
            tr = next((r for r in f["tracks"] if r["index"] == idx), None)
            if not tr or tr["prior_id"] is None:
                continue
            offset = f["offset"]
            if paths and 2 <= abs(offset) <= 8:
                ids[int(offset > 0)].append((tr["prior_id"], tr["id"]))
            if paths and 3 <= offset <= 8 and labels[j - 2] and labels[j + 2]:
                v = [
                    (b - a) / (times[j + 2] - times[j - 2])
                    for a, b in zip(labels[j - 2][1], labels[j + 2][1])
                ]
                tr["review_velocity"] = v
                metrics["velocity"].append(
                    [
                        math.dist(v, p)
                        for p in (tr["prior_velocity"], [tr["vx"], tr["vy"]])
                    ]
                )
            if paths and not -5 <= offset <= 8:
                continue
            if not paths and (
                tr["samples"] < 3 or math.hypot(*tr["prior_velocity"]) < 0.2
            ):
                continue
            for h, dt in enumerate(HORIZONS):
                end = times[j] + dt
                k = bisect_left(times, end)
                if (
                    k >= len(labels)
                    or not labels[k]
                    or not labels[k - 1]
                    or times[k] - times[k - 1] > 0.08
                ):
                    continue
                a, b = labels[k - 1][1], labels[k][1]
                if math.dist(a, b) > 0.32:
                    continue
                frac = (end - times[k - 1]) / (times[k] - times[k - 1])

                def interp(a, b, frac=frac):
                    return [x + (y - x) * frac for x, y in zip(a, b)]

                point = tr["comparison"][h]
                if point["target"] is not None:
                    raise ValueError("Overlapping reference labels")
                point["target"] = interp(a, b)
                f["eligible"][h] += 1
                later = []
                for m in (k - 1, k):
                    if m not in silhouettes:
                        silhouettes[m] = _silhouettes(jpeg(start + m), plane)
                    uv = frames[m]["detections"][labels[m][0]]["center"]
                    matches = [
                        xy for px, xy in silhouettes[m] if math.dist(px, uv) < 15
                    ]
                    if len(matches) == 1:
                        later.append(matches[0])
                if len(later) == 2:
                    q = interp(*later)
                    metrics["visible"].append(
                        [
                            h,
                            *[
                                100 * math.dist(pos, q)
                                for pos in (point["before"], tr["future"][h][1:3])
                            ],
                        ]
                    )
        if paths and min(map(len, ids)) >= 2:
            metrics["paths"].append(
                [len({row[k] for side in ids for row in side}) == 1 for k in range(2)]
            )
    return frames, metrics


def means(rows):
    return {"pairs": len(rows), "means": [fmean(c) for c in zip(*rows)]}


def _crossings(root, marks, surface):
    """Earlier near misses use one-based frame numbers and no contact labels."""
    source = root / "crossing01"
    data, jpeg = replay(source)
    if data["incomplete"] or data["mode"] != "Stationary":
        raise ValueError("Need a complete stationary recording")
    meta = json.loads((source / "manifest.json").read_text())
    counts = []
    for number, event in enumerate(json.loads(marks.read_text())["passes"], 1):
        _, stats = _event(
            data["frames"], jpeg, meta, number, event["mark"] - 1, [], surface, False
        )
        counts.append(len(stats["alerts"]))
    return {"marks": digest(marks), "alert_frames_by_pass": counts}


def run(root, marks, output, dev=False, crossings=None):
    output.mkdir(mode=0o700, parents=True, exist_ok=False)
    clips = {}
    reports = {"marks": digest(marks)}
    groups = {}
    entries = json.loads(marks.read_text())
    seen = set()
    for split, name, mark, paths in entries:
        window = {(name, i) for i in range(mark - 32, mark + 23)}
        if window.intersection(seen):
            raise ValueError("Overlapping excerpts")
        seen.update(window)
        if dev and not split.endswith("dev"):
            continue
        if (
            name not in ("rolls02", "collisions01")
            or split not in ("dev", "check", "free-dev", "free-check")
            or bool(paths) == split.startswith("free")
        ):
            raise ValueError("Expected a marked collision or an isolated free roll")
    for split, name, mark, paths in entries:
        if dev and not split.endswith("dev"):
            continue
        if name not in clips:
            data, jpeg = replay(root / name)
            meta = json.loads((root / name / "manifest.json").read_text())
            if data["incomplete"] or data["mode"] != "Stationary":
                raise ValueError("Need a complete stationary recording")
            clips[name] = data["frames"], jpeg, meta
        if mark < 32 or mark + 22 >= len(clips[name][0]):
            raise ValueError("Event outside recording")
    runs = []
    for split, name, mark, paths in entries:
        if split != "free-dev":
            continue
        raw, _, meta = clips[name]
        plane = Plane(meta["plane"], meta["device"])
        obs = []
        for f in raw[mark - 32 : mark + 23]:
            hits = [h for i, d in enumerate(f["detections"]) if (h := plane.hit(i, d))]
            if len(hits) == 1:
                obs.append((f["t"], hits[0]))
        runs.append(obs)
    surface = Surface.fit(runs)
    reports["surface"] = vars(surface)
    for num, (split, name, mark, paths) in enumerate(entries, 1):
        if dev and not split.endswith("dev"):
            continue
        frames, stats = _event(*clips[name], num, mark, paths, surface, not dev)
        group = groups.setdefault(split, [])
        group.append((frames, stats))
    for key, events in groups.items():
        joined = []
        for fs, _ in events:
            offset = joined[-1]["t"] + 0.05 if joined else 0
            for f in fs:
                f["t"] += offset
            joined.extend(fs)
        summary = summarize(joined)
        ids = [row for _, m in events for row in m["paths"]]
        scores = {
            "summary": summary,
            "post_velocity_mps": means([v for _, m in events for v in m["velocity"]]),
            "kept": [sum(x) for x in zip(*ids)],
            "lanes": len(ids),
            "warnings_before_mark": sum(
                any(
                    -5 <= offset < 0 and abs(offset / 20 + dt) <= 0.10
                    for offset, dt in m["alerts"]
                )
                for _, m in events
            ),
            "contour_cm": [
                means(
                    [row[1:] for _, m in events for row in m["visible"] if row[0] == h]
                )
                for h in range(len(HORIZONS))
            ],
            "events": [
                {
                    "number": fs[0]["passNumber"],
                    "summary": summarize(fs),
                    "paths": m["paths"],
                    "alerts": m["alerts"],
                    "velocity": means(m["velocity"]),
                }
                for fs, m in events
            ],
        }
        if key in ("dev", "check"):
            scores["before_mark"] = summarize([f for f in joined if f["offset"] < 0])
            scores["from_mark"] = summarize([f for f in joined if f["offset"] >= 0])
        reports[key] = scores
        if not dev:
            idx, selected = next(
                (
                    (i, tr["id"])
                    for i, f in enumerate(joined)
                    for tr in f["tracks"]
                    if tr["comparison"][1]["target"] and "contact" in tr
                ),
                next(
                    (
                        (i, tr["id"])
                        for i, f in enumerate(joined)
                        for tr in f["tracks"]
                        if tr["comparison"][1]["target"]
                    ),
                    (0, None),
                ),
            )
            write(
                output / (key + ".html"),
                html(
                    {
                        "title": {
                            "dev": "Impact · development",
                            "check": "Impact · check",
                            "free-dev": "Roll · calibration",
                            "free-check": "Roll · check",
                        }[key],
                        "impactStats": {
                            "paths": len(ids),
                            "kept": scores["kept"],
                            "velocity": scores["post_velocity_mps"]["means"],
                        },
                        "source": "Saved V8 · offline",
                        "mode": "Stationary",
                        "acceleration": True,
                        "motionReview": True,
                        "interactions": True,
                        "frames": joined,
                        "comparison": summary,
                        "start": idx,
                        "startTrack": selected,
                    }
                ),
            )
    if crossings is not None and not dev:
        reports["crossings"] = _crossings(root, crossings, surface)
    write(output / "comparison.json", json.dumps(reports, indent=2, allow_nan=False))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("marks", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--dev", action="store_true")
    parser.add_argument(
        "--crossings", type=Path, help="Optional crossing01 passes.json control"
    )
    args = parser.parse_args()
    os.umask(0o077)
    run(args.root, args.marks, args.out, args.dev, args.crossings)
