"""Recalculate V7 metrics from the local replay and publish aggregate counts only."""

import json
from pathlib import Path

from scripts.close_report import read, verify
from scripts.close_viewer import load
from scripts.compare_close import fuel, new_views, paired, prior, score
from scripts.compare_drive import (
    CONFIRM,
    FIRST,
    FROZEN,
    HOLD,
    INTERIM,
    REPLAY,
    VIDEO,
    select,
    verify_models,
)
from scripts.compare_joint import assignments
from scripts.drive_data import challenge, motion
from scripts.drive_profile import SNAPS, SPATIAL
from scripts.train_drive import checked_views

STILL = [k + s for s in ("", "_spatial") for k in FROZEN]
MOVING = STILL + [k + "_tracks" for k in FROZEN]
PANEL_NAMES = [
    "expanded",
    "fourteen_matches",
    "panorama",
    "bare-base-v5",
    "practice-mixed-v5",
    "broadcast",
    "color_practice",
]


def checked(folder, names):
    info, rows = load(folder)
    if info["sha256"] != FROZEN or info["frames"] != len(rows):
        raise ValueError("Different recordings or models")
    for r in rows:
        if (
            not r["same_raw"]
            or not r["same_fuel"]
            or any(fuel(r["v5"]) != fuel(r[n]) for n in names)
        ):
            raise ValueError("FUEL changed")
    return info, rows


def still(folder, original):
    info, rows = checked(folder, STILL)
    _, refs = checked(original, FROZEN)
    for r, ref in zip(rows, refs, strict=True):
        if any(r[k] != v for k, v in ref.items()):
            raise ValueError("Changed still or baseline")
    if info["panels"] != score(rows, STILL):
        raise ValueError("Still totals differ")
    return rows


def clip_ids(rows, model):
    """A single labeled opponent per positive confirmation clip, with no crossing."""
    last = None
    counts = {"links": 0, "switches": 0, "found_after_gap": 0, "same_id_after_gap": 0}
    for r in rows:
        if r["start"]:
            last = None
        if r["role"] != "new":
            continue
        truth = [d["bbox_xyxy"] for d in r["truth"]]
        if len(truth) > 1:
            raise ValueError("Multi-object clips need reviewed identity labels")
        if not truth:
            last = None
            continue
        hits = [h for h in r[model] if h["label"] == "robot"]
        match = next(
            (h["robot_track_id"] for h, i in assignments(truth, hits) if i is not None),
            None,
        )
        if match is None:
            continue
        if last is not None:
            if last[0] + 1 == r["index"]:
                counts["links"] += 1
                counts["switches"] += int(last[1] != match)
            else:
                counts["found_after_gap"] += 1
                counts["same_id_after_gap"] += int(last[1] == match)
        last = r["index"], match
    return counts


def video(folder):
    info, rows = checked(folder, MOVING)
    confirm = folder == CONFIRM
    previous = -2
    for r, (_, mark, stamp) in zip(rows, motion(confirm), strict=True):
        if (
            r["index"] != mark["index"]
            or r["sha256"] != mark["sha256"]
            or r["stamp"] != stamp
            or r["start"] != (r["index"] != previous + 1)
            or r["role"] != mark.get("role", "context")
            or r["truth"]
            != [{"label": "robot", "bbox_xyxy": b} for b in mark.get("boxes", [])]
            or r["known"] != (["robot"] if "boxes" in mark else [])
        ):
            raise ValueError("Misaligned sequence")
        previous = r["index"]
    runtime = read(folder / "runtime.json")
    if runtime != {
        "model": FROZEN["v7"],
        "individual": len(rows),
        "grouped": len(rows),
    }:
        raise ValueError("Missing app checks")
    panels = {
        role: paired(select(rows, role), "robot", MOVING)
        for role in ("new", "old")
        if select(rows, role)
    }
    if panels != info["panels"]:
        raise ValueError("Video totals differ")
    result = {
        "frames": len(rows),
        "reference": info["frames_sha256"],
        "panels": panels,
        "opencv": runtime,
        "tracker_ms_p50_p95": info["tracker_ms"],
    }
    if confirm:
        result["continuity"] = {k: clip_ids(rows, k + "_tracks") for k in FROZEN}
    else:
        # Optional, archived experiments. Never regenerate these with the final rules.
        trials = {}
        for label, trial_dir in (
            ("initial", FIRST),
            ("fusion_only_with_loose_history", INTERIM),
        ):
            if (trial_dir / "scores.json").exists():
                _, trial = checked(trial_dir, ["v7_tracks"])
                if any(
                    any(a[k] != b[k] for k in ("sha256", "truth", "role", "v7"))
                    for a, b in zip(rows, trial, strict=True)
                ):
                    raise ValueError("Incompatible tracker trial")
                trials[label] = paired(
                    select(trial, "new"), "robot", ["v5", "v7_tracks"]
                )["models"]["v7_tracks"]
        result["development_trials"] = trials
    return result


def report():
    verify_models()
    history = verify(REPLAY, FROZEN, list(prior()) + list(new_views()), version="v7")
    rows = still(SPATIAL, REPLAY)
    panels = score(rows, STILL)
    if len(rows) != 1913:
        raise ValueError("Incomplete replay")
    runtime = read(SPATIAL / "runtime.json")
    if runtime != {
        "model": FROZEN["v7"],
        "individual": len(rows),
        "grouped": len(rows),
    }:
        raise ValueError("Missing spatial app checks")
    history["spatial_opencv"] = runtime
    stress = read(REPLAY / "stress.json")
    if (
        stress["sha256"] != FROZEN
        or stress["identical_raw_and_fuel"] != 2028
        or set(stress["trials"])
        != {"brightness_60pct", "horizontal_3px", "horizontal_7px"}
    ):
        raise ValueError("Missing sensitivity checks")
    history["standard_stress"] = stress
    history["panels"] = {
        k: panels[k]["fuel" if k == "color_practice" else "robot"] for k in PANEL_NAMES
    }
    shots = still(SNAPS, HOLD)
    for r, (_, ref) in zip(shots, challenge(), strict=True):
        if any(r[k] != v for k, v in ref.items()):
            raise ValueError("Changed cross-camera inputs")
    return {
        "sha256": FROZEN,
        "training_views": checked_views(),
        "box_iou": 0.5,
        "confidence": 0.25,
        "nms": 0.45,
        "historical": history,
        "snapshots": paired(shots, "robot", STILL),
        "motion_development": video(VIDEO),
        "motion_confirmation": video(CONFIRM),
    }


if __name__ == "__main__":
    path = Path("docs/benchmarks/joint-v7.json")
    path.write_text(json.dumps(report(), indent=2, allow_nan=False) + "\n")
    print(path)
