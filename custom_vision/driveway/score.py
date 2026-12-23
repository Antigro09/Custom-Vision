"""Match independently annotated future positions, including rows with missing identity."""

import csv
import math
from statistics import fmean, median

from .geometry import HORIZONS


def score(data, file):
    if data.get("incomplete") or data["mode"] != "Stationary":
        raise ValueError(
            "Scoring needs a complete stationary clip in the measured robot frame"
        )
    used = set()
    results = {}
    for row in csv.DictReader(file):
        n = int(row["frame"])
        dt = int(row["horizon_ms"]) / 1000
        h = HORIZONS.index(dt)
        key = (n, dt, row["ball"])
        if n < 1 or n > len(data["frames"]) or key in used or not row["ball"].strip():
            raise ValueError("Use unique, numbered frames and physical ball names")
        used.add(key)
        f = data["frames"][n - 1]
        origin = float(row["forecast_origin_s"])
        if not math.isfinite(origin) or abs(origin - f["t"]) > 0.001:
            raise ValueError("Origin time does not match frame")
        gt = (float(row["future_x_m"]), float(row["future_y_m"]))
        if not all(math.isfinite(x) for x in gt):
            raise ValueError("Missing reference position")
        group = results.setdefault(
            str(round(dt * 1000)),
            {"requested": 0, "wrong_id": 0, "missing": 0, "hidden": 0, "errors": []},
        )
        group["requested"] += 1
        if row["track_id"] == "wrong":
            group["wrong_id"] += 1
            continue
        tr = next((t for t in f["tracks"] if str(t["id"]) == row["track_id"]), None)
        if not tr or tr["samples"] < 3:
            group["missing"] += 1
            continue
        group["hidden"] += int(tr["age"] > 0)
        cv = [a + (dt + tr["age"]) * v for a, v in zip(tr["last"], tr["cv"])]
        group["errors"].append(
            [
                100 * math.dist(gt, point)
                for point in (tr["last"], cv, tr["future"][h][1:3])
            ]
        )
    if not used:
        raise ValueError("Empty labels")
    for group in results.values():
        errors = group.pop("errors")
        group["scored"] = len(errors)
        for name, col in zip(["last_cm", "cv_cm", "tracker_cm"], zip(*errors)):
            group[name] = {
                "mean": fmean(col),
                "median": median(col),
                "p95": sorted(col)[math.ceil(0.95 * len(col)) - 1],
            }
    return results
