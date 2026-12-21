"""Publish aggregate V5 results only, with paired whole-match sensitivity checks."""

from __future__ import annotations

import argparse
import json
from collections import Counter
from pathlib import Path

import numpy as np

from scripts.calibrate_robot import LOCKED
from scripts.joint_data import digest
from scripts.mounted_report import MODELS, paired, replay_panels
from scripts.robot_sources import (
    AUDIT,
    CALIBRATION,
    CONFIRM_DRIVES,
    EXPANSION,
    FRESH,
    REPLICAS,
)

TARGETS = (("precision", "v3"), ("recall", "v4"))


def sensitivity(table):
    """Drop each match as a unit. These are sensitivity ranges, not confidence intervals."""
    if len(table) < 2:
        raise ValueError("Need multiple matches")
    # Axes are matches, versions and counts in that order.
    a = np.array(
        [
            [[row[m][field] for field in ("tp", "fp", "fn")] for m in MODELS]
            for row in table.values()
        ]
    )
    if np.any(a < 0) or np.any(np.ptp(a[:, :, 0] + a[:, :, 2], axis=1)):
        raise ValueError("Inconsistent truth across versions")
    keep = a.sum(axis=0) - a
    output = {}
    for column, (metric, reference) in enumerate(TARGETS, 1):
        den = keep[:, :, 0] + keep[:, :, column]
        if np.any(den[:, [MODELS.index(reference), -1]] == 0):
            raise ValueError("Undefined drop-one-match comparison")
        result = (
            keep[:, -1, 0] / den[:, -1]
            - keep[:, MODELS.index(reference), 0] / den[:, MODELS.index(reference)]
        )
        # Compare integer ratios directly. Precision must match or exceed V3,
        # while recall needs to strictly exceed V4.
        num = (
            keep[:, -1, 0] * den[:, MODELS.index(reference)]
            - keep[:, MODELS.index(reference), 0] * den[:, -1]
        )
        good = num >= 0 if metric == "precision" else num > 0
        output[metric + "_vs_" + reference] = {
            "min_points": float(result.min() * 100),
            "max_points": float(result.max() * 100),
            "passes": int(good.sum()),
            "omissions": len(keep),
            "delta_points_by_omitted_match": {
                k: round(100 * float(v), 4) for k, v in zip(table, result, strict=True)
            },
        }
    return output


def check_rows(a, b):
    if len(a) != len(b) or not a:
        raise ValueError("Different sizes or empty replays")
    for left, right in zip(a, b, strict=True):
        if not all(
            left[k] == right[k]
            for k in ("group", "sha256", "truth", "size", "known", "v2", "v3", "v4")
        ):
            raise ValueError("Unmatched rows or baseline drift")
        if not all(row["same_raw"] and row["same_fuel"] for row in (left, right)):
            raise ValueError("FUEL regression")
        if left["group"] in (CALIBRATION, EXPANSION):
            raise ValueError("Calibration examples cannot be reported as tests")


def runtime_parity(folder, count, model_hash, reference_hash):
    """Publish only complete grouped and ungrouped app checks for this exact replay."""
    results = {}
    for grouped in (False, True):
        suffix = "-grouped" if grouped else ""
        file = folder / f"runtime-opencv_onnx{suffix}.json"
        if not file.exists():
            continue
        check = json.loads(file.read_text())
        totals = check["totals"]
        if (
            check["model_sha256"] != model_hash
            or check["reference_sha256"] != reference_hash
            or check["backend"] != "opencv_onnx"
            or check["group_fuel"] is not grouped
            or check["matched_frames"] != count
            or check["frames"] != count
            or check["different_frames"]
            or check["max_allowed_box_error_px"] != 0.1
            or check["max_allowed_score_error"] != 0.001
            or any(
                totals[f"{k}_reference_boxes"] != totals[f"{k}_app_boxes"]
                for k in ("fuel", "robot")
            )
        ):
            raise ValueError(f"Failed or stale app replay in {file.name}")
        results["grouped" if grouped else "single"] = {
            key: check[key]
            for key in (
                "backend",
                "matched_frames",
                "totals",
                "max_allowed_box_error_px",
                "max_allowed_score_error",
            )
        }
    if len(results) == 1:
        raise ValueError("Missing paired app check")
    return results


def summarize(folder, rows):
    def load(name):
        return json.loads((folder / name).read_text())

    report = load("comparison.json")
    scores = load("scores.json")
    curves = load("curves.json")
    stress = load("stress.json")
    groups = replay_panels(scores["groups"])
    expanded = "expanded" in groups
    count = 606 if expanded else 521
    more = (
        ("replication", "fourteen_matches", "post_calibration", "expanded")
        if expanded
        else ()
    )
    if (
        any(d["sha256"] != scores["sha256"] for d in (report, curves, stress))
        or curves["frames_sha256"] != digest(folder / "frames.json")
        or report["prior_frames_verified"] != 467
        or any(
            report[k] != len(rows)
            for k in ("frames", "identical_raw", "identical_fuel")
        )
        or stress["frames_per_condition"] != count
        or stress["identical_raw_and_fuel"] != count * 4
        or scores["frames"] != (1843 if expanded else 1758)
    ):
        raise ValueError("Missing or stale V5 comparison")
    panels = report["panels"]
    coverage = {}
    for panel in groups:
        if not panels[panel].get("robot"):
            continue
        totals = Counter()
        for key in groups[panel]:
            totals.update(scores["robot_candidate_coverage"][key])
        labels = panels[panel]["robot"]["models"]["v5"]
        if (
            not 0
            <= totals["eligible"]
            <= totals["localized"]
            <= totals["robots"]
            == labels["tp"] + labels["fn"]
        ):
            raise ValueError(f"Bad candidate coverage for {panel}")
        coverage[panel] = dict(totals)
    results = {}
    for group in (
        *groups,
        *FRESH,
        *AUDIT,
        *CONFIRM_DRIVES,
        *(REPLICAS if expanded else ()),
        "broadcast",
        "practice-mixed-v5",
        "bare-base-v5",
        "mounted-fuel-v4",
        "mixed-v2",
        "tiny-piles",
        "medium-piles",
    ):
        section = panels[group]
        for cls, part in section.items():
            if not part:
                continue
            if part != paired(
                [r for r in rows if r["group"] in groups.get(group, (group,))], cls
            ):
                raise ValueError(f"Stale scores in {group}")
        if section.get("robot"):
            robot = section["robot"]
            results[group] = {"models": robot["models"], "differences": robot["v5_vs"]}
    for key in ("nine_matches", "confirmation", *more[:-1]):
        results[key]["omit_one_match"] = sensitivity(
            {m: results[m]["models"] for m in groups[key]}
        )

    def slim(data):
        return {
            k: data[k]
            for k in ("frames", "tp", "fp", "fn", "precision", "recall", "f1")
        }

    return {
        "sha256": report["sha256"],
        "robot_logit_shift": scores.get("robot_shift", 0),
        "motion_stride": scores.get("motion_stride"),
        "extra_manifests": scores["extra_manifests"],
        "frames": len(rows),
        "identical_raw_and_fuel": len(rows),
        "historical_frames_verified": report["prior_frames_verified"],
        "desktop_forward_decode_ms": report["desktop_forward_decode_ms"],
        "app_parity": runtime_parity(
            folder, len(rows), scores["sha256"]["v5"], curves["frames_sha256"]
        ),
        "candidate_coverage": coverage,
        "robots": results,
        "fuel_same_for_all": {
            k: slim(panels[k]["fuel"]["models"]["v5"])
            for k in (
                "entire",
                *more,
                "color_practice",
                "mounted-fuel-v4",
                "mixed-v2",
                "tiny-piles",
                "medium-piles",
            )
        },
        "robot_curve_diagnostics": {
            k: {
                m: {
                    "area_from_0_01": d["area_from_0_01"],
                    "at_75pct_precision": d["at_75pct_precision"],
                }
                for m, d in curves["panels"][k]["models"].items()
            }
            for k in ("entire", "nine_matches", "confirmation", *more)
        },
        "stress_onboard": {
            k: {m: slim(v) for m, v in stress[k]["onboard"]["models"].items()}
            for k in (
                "reference",
                "brightness_60pct",
                "horizontal_3px",
                "horizontal_7px",
            )
        },
        "stress_identical_raw_and_fuel": stress["identical_raw_and_fuel"],
    }


def publish(primary, calibrated, output, motion=None):
    a, b = (json.loads((p / "frames.json").read_text()) for p in (primary, calibrated))
    check_rows(a, b)
    out = {
        "scope": "Private desktop detector replay. Scores count appearances. No device validation.",
        "settings": {"confidence": 0.25, "nms": 0.45, "iou": 0.50, "image_size": 512},
        "v5": summarize(primary, a),
        "v5_calibrated": summarize(calibrated, b),
    }
    if (
        out["v5"]["sha256"]["v5"] != LOCKED
        or out["v5"]["robot_logit_shift"] != 0
        or out["v5_calibrated"]["robot_logit_shift"] != -0.2
        or out["v5_calibrated"]["sha256"]["v5"]
        != "078644497853f841114b171f6fc39a0a0f29eca563b570745f6b1d951845de0b"
    ):
        raise ValueError("Wrong V5 exports")
    if motion is not None:
        c = json.loads((motion / "frames.json").read_text())
        check_rows(a, c)
        variant = summarize(motion, c)
        if (
            variant["robot_logit_shift"] != -0.30
            or variant["motion_stride"] != 16
            or variant["sha256"]["v5"]
            != "dfee66f8939fb8c6f4ae9b8368afee0fdf47b1c8db7c8df0264d81b2941db566"
        ):
            raise ValueError("Wrong motion specialist")
        out["v5_motion"] = variant
    output.write_text(json.dumps(out, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("primary", type=Path)
    p.add_argument("calibrated", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--motion", type=Path, help="Optional motion-specialized V5 replay")
    a = p.parse_args()
    publish(a.primary, a.calibrated, a.output, a.motion)
