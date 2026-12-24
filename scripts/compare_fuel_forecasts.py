"""Private, stationary room replay. Current signed acceleration vs release-aware forecasts."""

import argparse
import base64
import json
import math
import os
from pathlib import Path
from statistics import fmean

from frc_world_model.fuel_acceleration import accelerated_record
from frc_world_model.fuel_forecast import forecast_record
from frc_world_model.fuel_motion import HORIZONS, rank

from custom_vision.driveway.assist import MotionConfirmation
from custom_vision.driveway.assisted_scene import AssistedScene
from custom_vision.driveway.compare import write
from custom_vision.driveway.crossings import centers
from custom_vision.driveway.geometry import Plane
from custom_vision.driveway.session import html
from scripts.assist_scores import ASSIST_PARENTS, check_robot_outputs, engine_pair
from scripts.check_fuel_replay import BASE_SHA
from scripts.compare_fuel_acceleration import (
    along_track,
    crossing_targets,
    error_statistics,
)
from scripts.forecast_solo import solo_frames
from scripts.joint_data import digest
from scripts.train_fuel_motion import V8, checked, frame


def apply_pair(f, tracker, t):
    """Freeze the track and direction before either read-only forecast."""
    drag = tracker.drag if isinstance(tracker, AssistedScene) else tracker.default_drag
    records = []
    for direct in f["tracks"]:
        tr = tracker.tracks[direct["id"]]
        old = accelerated_record(tr, t, drag)
        new = forecast_record(tr, t, drag)
        new.update(
            prior_velocity=[direct["vx"], direct["vy"]],
            prior_stop=old["stop_xy"],
            prior_model=old["model"],
            prior_acceleration=old["acceleration"],
            comparison=[
                {
                    "before": p[1:3],
                    "target": None,
                    "errors": [None, None],
                    "overshoot": None,
                }
                for p in old["future"]
            ],
        )
        records.append(new)
    f["tracks"] = records
    current = [
        r
        for r in records
        if r["index"] is not None and not f["detections"][r["index"]].get("assisted")
    ]
    f["choices"] = {str(dt): rank(current, (0.0, 0.0), dt) for dt in HORIZONS}


def summarize(frames):
    """Attach full precision paired errors. Missing references have no error value."""
    rows = []
    for h, dt in enumerate(HORIZONS):
        pairs, along = [], []
        for f in frames:
            for tr in f["tracks"]:
                point = tr["comparison"][h]
                q = point["target"]
                if q is None:
                    continue
                locations = (point["before"], tr["future"][h][1:3])
                point["errors"] = [100 * math.dist(p, q) for p in locations]
                pairs.append(point["errors"])
                signed = [along_track(tr["prior_velocity"], q, p) for p in locations]
                if None not in signed:
                    point["overshoot"] = signed
                    along.append(signed)
        rows.append(
            dict(
                ms=round(dt * 1000),
                eligible=sum(f["eligible"][h] for f in frames),
                old=len(pairs),
                new=len(pairs),
                **error_statistics(pairs, along),
                mean_short_cm=[fmean(max(0, -v) for v in col) for col in zip(*along)],
            )
        )
    return rows


def crossing_pass(data, jpeg, p, number, plane, drag, run):
    """Reset all detector and motion memory at each pass. Score after prediction."""
    verifier = MotionConfirmation()
    scenes = {key: AssistedScene(plane, drag) for key in (*ASSIST_PARENTS, "confirmed")}
    frames = {key: [] for key in scenes}
    start = p["mark"] - 19
    points = []
    for i in range(start, start + 37):
        t = data["frames"][i]["t"]
        hits, weak = run(frame(jpeg, i))
        jpg = jpeg(i)
        points.append(centers(jpg))
        for key, scene in scenes.items():
            if key == "confirmed":
                state = scene.update(t, verifier.update(t, hits), weak["v8"])
            else:
                parent = ASSIST_PARENTS[key]
                state = scene.update(t, hits[parent], weak[parent])
            hits[key] = state["detections"]
            f = dict(
                t=t - data["frames"][start]["t"],
                sourceTime=t,
                sourceFrame=i + 1,
                segment=number,
                passNumber=number,
                offset=i - start - 18,
                link="off",
                eligible=[0] * len(HORIZONS),
                **state,
            )
            apply_pair(f, scene, t)
            if key == "confirmed":
                f["jpg"] = base64.b64encode(jpg).decode()
            frames[key].append(f)
        check_robot_outputs(hits)
    for subset in frames.values():
        for h, dt in enumerate(HORIZONS):
            for f, tr, q in crossing_targets(
                subset, points, plane, dt, through_only=dt == 1.0
            ):
                f["eligible"][h] += 1
                tr["comparison"][h]["target"] = q
    return frames


def inspector(frames, title, results):
    # Start with an overshoot from the previous accelerating fit if available.
    # Selection depends only on the previous model, never on whether we win.
    examples = [
        (tr["prior_model"] == "accelerating" and past > 0, past, i, tr["id"])
        for i, f in enumerate(frames)
        for tr in f["tracks"]
        if (signed := tr["comparison"][-1]["overshoot"]) is not None
        for past in [signed[0]]
    ]
    _, _, start, selected = max(examples, default=(False, 0, 0, None))
    return html(
        {
            "title": title,
            "source": "Offline replay",
            "mode": "Stationary",
            "acceleration": True,
            "motionReview": True,
            "frames": frames,
            "comparison": results,
            "start": start,
            "startTrack": selected,
        }
    )


def review(root, out):
    clip = root / "crossing01"
    analysis = root / "analysis"
    data, jpeg, passes = checked(clip, analysis)
    candidate = analysis / "motion.onnx"
    split = digest(analysis / "passes.json")
    if (
        digest(V8) != BASE_SHA
        or json.loads(candidate.with_suffix(".json").read_text())["training_sha256"]
        != split
    ):
        raise ValueError("Wrong detector or split")
    meta = json.loads((clip / "manifest.json").read_text())
    plane = Plane(meta["plane"], meta["device"])
    run = engine_pair({"v8": V8, "candidate": candidate}, shared=True)
    # The extra check uses the last two detector-fit passes of this specific session.
    # These are separate from motion development, not held out from detector fitting.
    if [p["split"] for p in passes] != ["fit"] * 5 + ["test"] * 3:
        raise ValueError("Expected the eight-pass room split")
    out.mkdir(mode=0o700, parents=True, exist_ok=False)
    report = {
        "order": ["current", "revised"],
        "split_sha256": split,
        "detector_sha256": digest(candidate),
    }
    for name, numbers, page in (
        ("original", (6, 7, 8), "Inspector"),
        ("extra", (4, 5), "Extra"),
        ("development", (1, 2, 3), None),
    ):
        groups = {k: [] for k in (*ASSIST_PARENTS, "confirmed")}
        individual = {}
        for number in numbers:
            segment = crossing_pass(
                data, jpeg, passes[number - 1], number, plane, meta["drag"], run
            )
            for k, fs in segment.items():
                offset = groups[k][-1]["t"] + 0.05 if groups[k] else 0
                for f in fs:
                    f["t"] += offset
                groups[k].extend(fs)
            individual[number] = summarize(segment["confirmed"])
        rows = {k: summarize(fs) for k, fs in groups.items()}
        report[name] = {"passes": individual, "summary": rows}
        if page:
            title = f"Two FUEL · passes {numbers[0]}–{numbers[-1]}"
            write(
                out / f"{page}.html",
                inspector(groups["confirmed"], title, rows["confirmed"]),
            )
    frames, sha, stop = solo_frames(
        root / "solo.jsonl", root / "room-9/build/room-plane.json", apply_pair
    )
    report["solo"] = {
        "input_digest": sha,
        "final_stop": stop,
        "summary": summarize(frames),
    }
    write(
        out / "Solo.html", inspector(frames, "Single FUEL", report["solo"]["summary"])
    )
    write(out / "comparison.json", json.dumps(report, indent=2, allow_nan=False))
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("out", type=Path)
    args = p.parse_args()
    os.umask(0o077)
    report = review(args.root, args.out)
    print(json.dumps(report["original"]["summary"]["confirmed"]))


if __name__ == "__main__":
    main()
