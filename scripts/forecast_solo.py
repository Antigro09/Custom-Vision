"""Replay a stationary, single-ball clip on the original scoring mask."""

import base64
import json

from frc_world_model.fuel_motion import HORIZONS

from custom_vision.driveway.compare import (
    forecasts,
    freeze,
    load_clip,
    reference,
    yellow_center,
)
from custom_vision.driveway.geometry import Scene
from scripts.compare_fuel_acceleration import final_stop


def solo_frames(clip, survey, apply):
    """Apply both predictors causally. Attach camera references only after replay."""
    frames, plane, digest = load_clip(clip, survey)
    rows = freeze(frames, digest)["rows"]
    before = [f["tracks"][0].copy() if f["tracks"] else None for f in frames]
    drag = (
        json.loads((clip / "manifest.json").read_text())["drag"]
        if clip.is_dir()
        else 0.65
    )
    scene = Scene(plane, drag)
    for f in frames:
        state = scene.update(f["t"], f["detections"])
        if f["tracks"] != state["tracks"]:
            raise ValueError("Track association changed during paired replay")
        apply(f, scene.tracker, f["t"])

    points = [
        yellow_center(base64.b64decode(f["jpg"], validate=True), plane) for f in frames
    ]
    times = [f["t"] for f in frames]
    # Preserve the original approach mask, but compare the previous acceleration
    # model's actual stop estimate instead of reconstructing a constant-drag stop.
    stops = [f["tracks"][0]["prior_stop"] if f["tracks"] else None for f in frames]
    stop_summary = final_stop(frames, points, before, prior_stops=stops)
    for i, (f, row) in enumerate(zip(frames, rows, strict=True)):
        f.update(
            sourceFrame=i + 1,
            segment=0,
            passNumber=None,
            sourceTime=times[i],
            t=times[i] - times[0],
            origin=row["moving"],
            eligible=[],
        )
        paired = row["before"] is not None and forecasts(f) is not None
        for h, dt in enumerate(HORIZONS):
            q = reference(times, points, times[i] + dt) if f["origin"] else None
            f["eligible"].append(q is not None)
            if paired and q is not None:
                f["tracks"][0]["comparison"][h]["target"] = q
    return frames, digest, stop_summary
