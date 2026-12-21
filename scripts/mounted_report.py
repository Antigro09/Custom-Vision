"""Summarize matched V5 replay without pooling practice footage with onboard matches."""

from __future__ import annotations

import argparse
import json
from collections import Counter
from pathlib import Path

from scripts.compare_joint import counts, unmatched
from scripts.compare_mounted import same_fuel
from scripts.robot_sources import AUDIT, CONFIRM_DRIVES, FRESH, FUEL, MIXED, REPLICAS

ORIGINAL = (
    "mounted-v2",
    "mounted-extra-v2",
    "mounted-field-v3",
    "mounted-scr-v3",
    "mounted-south-v4",
    "mounted-blind-v4",
)
MODELS = ("v2", "v3", "v4", "v5")
PANELS = {
    "original": ORIGINAL,
    "new": FRESH,
    "combined": ORIGINAL + FRESH,
    "new_without_190": FRESH[:2],
    "color_practice": (FUEL, *MIXED),
}


def replay_panels(groups):
    replicas = set(groups).intersection(REPLICAS)
    if replicas and not set(REPLICAS + CONFIRM_DRIVES).issubset(groups):
        raise ValueError("Missing replication or confirmation match")
    final = set(groups).intersection(CONFIRM_DRIVES)
    if final and not set(AUDIT + CONFIRM_DRIVES).issubset(groups):
        raise ValueError("Missing confirmation or supplemental match")
    if not set(groups).intersection(AUDIT):
        return PANELS
    if not set(AUDIT).issubset(groups):
        raise ValueError("Missing supplemental match")
    panels = {
        **PANELS,
        "audit": AUDIT,
        "five_matches": FRESH + AUDIT,
        "all_onboard": ORIGINAL + FRESH + AUDIT,
        "five_without_190": (*FRESH[:2], AUDIT[0]),
    }
    if final:
        panels.update(
            confirmation=CONFIRM_DRIVES,
            nine_matches=FRESH + AUDIT + CONFIRM_DRIVES,
            entire=ORIGINAL + FRESH + AUDIT + CONFIRM_DRIVES,
            nine_without_190=(*FRESH[:2], AUDIT[0], CONFIRM_DRIVES[0]),
        )
    if replicas:
        panels.update(
            replication=REPLICAS,
            post_calibration=CONFIRM_DRIVES + REPLICAS,
            fourteen_matches=panels["nine_matches"] + REPLICAS,
            expanded=panels["entire"] + REPLICAS,
        )
    return panels


def ratios(c):
    a, b, d = c["tp"], c["fp"], c["fn"]
    return {
        "precision": a / (a + b) if a + b else None,
        "recall": a / (a + d) if a + d else None,
        "f1": 2 * a / (2 * a + b + d) if 2 * a + b + d else None,
    }


def paired(rows, cls):
    """Count recovered and lost labels separately. A net gain can hide a regression."""
    totals = {m: Counter() for m in MODELS}
    differences = {m: Counter() for m in ("v3", "v4")}
    n = 0
    for row in rows:
        if cls not in row["known"]:
            continue
        n += 1
        truth = [d["bbox_xyxy"] for d in row["truth"] if d["label"] == cls]
        missed = {}
        errors = {}
        for m in MODELS:
            hits = [x for x in row[m] if x["label"] == cls]
            missed[m] = unmatched(truth, hits)
            c = counts(truth, hits, row["size"][::-1])
            errors[m] = c["fp"] + c["fn"]
            c["matched_iou75"] = len(truth) - len(unmatched(truth, hits, 0.75))
            totals[m].update(c)
        for m, diff in differences.items():
            delta = errors[m] - errors["v5"]
            diff.update(
                recovered=len(missed[m] - missed["v5"]),
                lost=len(missed["v5"] - missed[m]),
                fewer_errors=int(delta > 0),
                more_errors=int(delta < 0),
                same_errors=int(delta == 0),
            )
    if not n:
        return None
    return {
        "models": {m: dict(c, **ratios(c)) for m, c in totals.items()},
        "v5_vs": differences,
    }


def verify_legacy(rows, prior):
    """No relabeling, image substitutions or decoder changes on published baselines."""
    if len(prior) != 467 or len(rows) < len(prior):
        raise ValueError("Incomplete historical replay")
    for i, (row, old) in enumerate(zip(rows[: len(prior)], prior, strict=True)):
        for key in ("group", "size", "known", "truth", "sha256", "v2", "v3", "v4"):
            if row[key] != old[key]:
                raise ValueError(f"Prior frame {i} differs for {key}")
    return len(prior)


def report(folder, previous=None):
    rows = json.loads((folder / "frames.json").read_text())
    scores = json.loads((folder / "scores.json").read_text())
    if scores["frames"] != len(rows) or {
        k: scores[k] for k in ("confidence", "nms", "iou")
    } != {"confidence": 0.25, "nms": 0.45, "iou": 0.5}:
        raise ValueError("Unexpected comparison settings")
    if not all(r["same_raw"] and r["same_fuel"] and same_fuel(r) for r in rows):
        raise ValueError("FUEL regression or changed box coordinates")
    result = {
        "sha256": scores["sha256"],
        "frames": len(rows),
        "identical_fuel": scores["identical_fuel"],
        "identical_raw": scores["identical_raw"],
        "desktop_forward_decode_ms": scores["desktop_forward_decode_ms"],
    }
    if previous is not None:
        result["prior_frames_verified"] = verify_legacy(
            rows, json.loads((previous / "frames.json").read_text())
        )
    panels = {}
    for name, scope in replay_panels(scores["groups"]).items():
        panel = [r for r in rows if r["group"] in scope]
        if {r["group"] for r in panel} != set(scope):
            raise ValueError(f"Missing scenes for {name}")
        panels[name] = {c: paired(panel, c) for c in ("robot", "fuel")}
    for group in scores["groups"]:
        panel = [r for r in rows if r["group"] == group]
        panels[group] = {c: paired(panel, c) for c in scores["groups"][group]}
    result["panels"] = panels
    (folder / "comparison.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n"
    )
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--previous", type=Path)
    args = parser.parse_args()
    result = report(args.folder, args.previous)
    for name in replay_panels(result["panels"]):
        print(name)
        for m, c in result["panels"][name]["robot"]["models"].items():
            print(m, c["tp"], c["fp"], c["fn"], c["alarm"], c["precision"], c["recall"])
