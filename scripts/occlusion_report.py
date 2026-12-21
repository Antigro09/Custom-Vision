"""Verify V8 frame alignment and export aggregate evidence, excluding videos and weights."""

import json
from pathlib import Path

from scripts.close_report import verify
from scripts.close_viewer import load
from scripts.compare_close import fuel, new_views, paired, prior, score
from scripts.compare_drive import select, verify_models
from scripts.compare_occlusion import MODELS, OUT, PINS, occluded
from scripts.drive_data import challenge, motion
from scripts.drive_report import clip_ids
from scripts.joint_data import digest
from scripts.occlusion_runtime import VIDEOS
from scripts.train_occlusion import FEATURE_HASH, HERE, OUTPUT, REVIEW
from scripts.turn_replay import turn


def small(panel):
    return {
        k: {a: s[a] for a in ("frames", "tp", "fp", "fn", "precision", "recall")}
        for k, s in panel["models"].items()
    }


def sequences(name):
    folder = OUT.parent / ("joint-v8-" + name)
    info, rows = load(folder)
    app = json.loads((folder / "runtime.json").read_text())
    if (
        info["sha256"] != PINS
        or len(rows) != info["frames"]
        or app != {"model": PINS["v8"], "grouped": len(rows), "individual": len(rows)}
    ):
        raise ValueError("Unmatched video or application")
    stream = {
        "motion": motion(),
        "confirm": motion(True),
        "turn": turn(),
        "occluded": occluded(),
    }[name]
    keys = [k + s for s in ("", "_spatial", "_tracks") for k in PINS]
    prev = None
    for (p, e, t), r in zip(stream, rows, strict=True):
        if (
            r["index"] != e["index"]
            or r["stamp"] != t
            or r["start"] != (prev is None or prev + 1 != r["index"])
            or digest(p) != r["sha256"]
            or r["role"] != e.get("role", "context")
            or r["known"] != (["robot"] if "boxes" in e else [])
            or r["truth"]
            != [{"label": "robot", "bbox_xyxy": b} for b in e.get("boxes", [])]
            or not r["same_raw"]
            or not r["same_fuel"]
            or any(fuel(r[k]) != fuel(r["v5"]) for k in keys)
        ):
            raise ValueError("Misaligned video, labels or FUEL")
        prev = r["index"]
    panels = {
        role: paired(select(rows, role), "robot", keys)
        for role in ("old", "new")
        if select(rows, role)
    }
    if info["panels"] != panels:
        raise ValueError("Video scores changed")
    result = {
        "frames": len(rows),
        "frames_sha256": info["frames_sha256"],
        "runtime": app,
        "panels": {k: small(v) for k, v in panels.items()},
        "tracker_ms_p50_p95": info["tracker_ms"],
    }
    if name != "motion":
        result["continuity"] = {k: clip_ids(rows, k + "_tracks") for k in PINS}
    return result


def report():
    verify_models(MODELS, PINS)
    training = json.loads((OUTPUT / "training.json").read_text())
    if (
        digest(HERE / "index.json") != REVIEW
        or digest(HERE / "features/index.json") != FEATURE_HASH
        or digest(OUTPUT / "training.json")
        != json.loads((OUTPUT / "last.json").read_text())["training_sha256"]
    ):
        raise ValueError("Training records changed")
    historical = verify(OUT, PINS, list(prior()) + list(new_views()), version="v8")
    historical["panels"] = {
        k: {c: small(m) for c, m in p.items()}
        for k, p in historical["panels"].items()
        if k
        in (
            "expanded",
            "fourteen_matches",
            "panorama",
            "color_practice",
            "bare-base-v5",
            "practice-mixed-v5",
        )
    }
    info, rows = load(OUT.parent / "joint-v8-challenge")
    if info["sha256"] != PINS or score(rows, PINS) != info["panels"]:
        raise ValueError("Wrong stills")
    for (_, ref), r in zip(challenge(), rows, strict=True):
        if (
            any(ref[k] != r[k] for k in ("group", "truth", "size", "known", "sha256"))
            or not r["same_raw"]
            or not r["same_fuel"]
        ):
            raise ValueError("Still drift")
    trials = json.loads((OUT / "stress.json").read_text())
    if (
        trials["sha256"] != PINS
        or trials["identical_raw_and_fuel"] != 2028
        or set(trials["trials"])
        != {"brightness_60pct", "horizontal_3px", "horizontal_7px"}
    ):
        raise ValueError("Incomplete stress replay")
    return {
        "scope": "Offline desktop comparison. Overlapping trials. No Jetson or hardware verification.",
        "models": PINS,
        "training": training,
        "historical": historical,
        "snapshots": {k: small(p["robot"]) for k, p in info["panels"].items()},
        "stress": {
            k: {g: small(v) for g, v in t.items()} for k, t in trials["trials"].items()
        },
        "synthetic_fuel_parity": trials["identical_raw_and_fuel"],
        "video": {k: sequences(k) for k in VIDEOS},
    }


if __name__ == "__main__":
    Path("docs/benchmarks/joint-v8.json").write_text(
        json.dumps(report(), indent=2, allow_nan=False) + "\n"
    )
