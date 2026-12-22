"""Score Jetson detections against the pinned offline V8 review. Export aggregates only."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np

from custom_vision.fuel_groups import group_fuel
from scripts.check_joint_runtime import agrees
from scripts.compare_close import paired, score
from scripts.compare_drive import select
from scripts.compare_joint import assignments
from scripts.drive_report import clip_ids
from scripts.occlusion_report import small
from scripts.replay_jetson_v8 import CLIPS, PANELS
from scripts.stage_v8 import PIN, sha


def agreement(frames, key, label):
    """Match device predictions to desktop predictions, independent of ground truth."""
    diffs = []
    desktop = device = 0
    for row in frames:
        refs = [r for r in row[key] if r["label"] == label]
        hits = [r for r in row["jetson"] if r["label"] == label]
        desktop += len(refs)
        device += len(hits)
        for d, i in assignments([r["bbox_xyxy"] for r in refs], hits):
            if i is not None:
                diffs.append(abs(d["confidence"] - refs[i]["confidence"]))
    return {
        "matched": len(diffs),
        "desktop_only": desktop - len(diffs),
        "device_only": device - len(diffs),
        "abs_confidence_delta_p50_95": np.percentile(diffs, [50, 95]).tolist()
        if diffs else None,
    }


def check_grouping(frames, raw, grouped):
    for field in ("reference", "engine", "model", "panel", "temporal"):
        if grouped[field] != raw[field]:
            raise ValueError("Grouped replay mismatch")
    if not grouped["grouped"]:
        raise ValueError("Expected grouped results")
    equal = tracks = boxes = clusters = 0
    for r, row in zip(frames, grouped["rows"], strict=True):
        if r["sha256"] != row["sha256"]:
            raise ValueError("Grouped frame mismatch")
        expected = group_fuel(r["jetson"], *r["size"])
        equal += int(agrees(expected, row["hits"]))

        def identities(ds):
            return sorted((d.get("robot_track_id"), d.get("temporal_recovery"))
                          for d in ds if d["label"] == "robot")

        tracks += int(identities(expected) == identities(row["hits"]))
        boxes += sum(d["label"] == "fuel" for d in row["hits"])
        clusters += sum(d.get("ball_count", 1) > 1 for d in row["hits"])
    return {
        "frames_agreeing": equal,
        "frames_same_id_sets": tracks,
        "fuel_boxes": boxes,
        "clusters": clusters,
        "total_ms_p50_95_99": np.percentile(
            [d["ms"] for d in grouped["rows"]], [50, 95, 99]
        ).tolist(),
    }


def compare(folder):
    baseline = json.loads(Path("docs/benchmarks/joint-v8.json").read_text())
    if baseline["models"]["v8"] != PIN:
        raise ValueError("Wrong desktop model")
    references = {
        "replay": baseline["historical"]["frames_sha256"],
        "challenge": "3245db21927534711f4ffd4b8d70d6b306d0e492a85f615af8b3a4c5080b0778",
        **{k: v["frames_sha256"] for k, v in baseline["video"].items()},
    }
    out = {"model": PIN, "panels": {}}
    engines = set()
    for panel in PANELS:
        source = Path("data") / ("joint-v8-" + panel) / "frames.json"
        result = json.loads((folder / (panel + ".json")).read_text())
        temporal = panel in CLIPS
        if (
            result["reference"] != sha(source)
            or result["reference"] != references[panel]
            or result["panel"] != panel
            or result["model"] != PIN
            or result["temporal"] != temporal
            or result["grouped"]
        ):
            raise ValueError("Reference or model drift")
        engines.add(result["engine"])
        frames = json.loads(source.read_text())
        device = result["rows"]
        for r, d in zip(frames, device, strict=True):
            if r["sha256"] != d["sha256"]:
                raise ValueError("Source drift")
            r["jetson"] = d["hits"]
        timing = np.percentile([d["ms"] for d in device], [50, 95, 99])
        entry = {
            "frames": len(frames),
            "reference": result["reference"],
            "total_ms_p50_95_99": timing.tolist(),
            "cuda_preprocessed": sum(d["cuda"] for d in device),
        }
        if (folder / "grouped").exists():
            alt = json.loads((folder / "grouped" / (panel + ".json")).read_text())
            entry["grouped"] = check_grouping(frames, result, alt)
        # The shared evaluator compares deltas against V5. Retain it as a control.
        key = "v8_tracks" if temporal else "v8"
        entry["desktop_agreement_iou50"] = {
            label: agreement(frames, key, label) for label in ("fuel", "robot")
        }
        if temporal:
            if panel != "motion":
                entry["continuity"] = {k: clip_ids(frames, k) for k in (key, "jetson")}
            entry["tracked"] = small(
                paired(select(frames, "new"), "robot", ["v5", "v7_tracks", "v8_tracks", "jetson"])
            )
        else:
            metrics = score(frames, ["v5", "v7", "v8", "jetson"])
            entry["standard"] = {
                k: {c: small(v) for c, v in row.items()}
                for k, row in metrics.items()
                if panel == "challenge"
                or k in ("expanded", "bare-base-v5", "color_practice", "panorama")
            }
        out["panels"][panel] = entry
    if len(engines) != 1:
        raise ValueError("Mixed engines")
    out["engine"] = engines.pop()
    return out


def summarize(packets):
    rows = [p for p in packets if p.get("connected") and "processing_ms" in p]
    if len(rows) < 2:
        raise ValueError("No usable camera run")
    stamps = np.array([r["capture_monotonic_us"] for r in rows], dtype=np.int64)
    if not np.all(np.diff(stamps) > 0):
        raise ValueError("Non-advancing camera timestamps")

    def percentiles(nums):
        return np.percentile(nums, [50, 95, 99]).tolist()

    return {
        "frames": len(rows),
        "other_packets": len(packets) - len(rows),
        "reader_skips": max(r["dropped_frames"] for r in rows),
        "duration_s": (int(stamps[-1]) - int(stamps[0])) / 1e6,
        "fps": (len(rows) - 1) * 1e6 / int(stamps[-1] - stamps[0]),
        "capture_gap_max_ms": float(np.max(np.diff(stamps))) / 1000,
        "capture_gap_over_50ms": int(sum(np.diff(stamps) > 50000)),
        "capture_gap_ms_p50_95_99": percentiles(np.diff(stamps) / 1000),
        "sizes": sorted({str(r["frame_size"]) for r in rows}),
        "cuda_preprocessed": sum(
            bool(r.get("inference_timings", {}).get("cuda_preprocess")) for r in rows
        ),
        "objects_reported": {
            label: sum(d["label"] == label for r in rows for d in r["detections"])
            for label in ("fuel", "robot")
        },
        "ms_p50_95_99": {
            k: percentiles([r[k] for r in rows])
            for k in ("detector_ms", "processing_ms", "queue_ms", "latency_ms")
        },
    }


def dashboard_window(rows):
    """Analyze one numeric dashboard export. Age uses the dashboard receipt clock."""
    if len(rows) < 2 or {r["pipeline"] for r in rows} != {"intake_objects"}:
        raise ValueError("Expected a single running intake camera")
    ids = np.array([int(r["frame_id"]) for r in rows])
    elapsed = -np.diff([float(r["age_ms"]) for r in rows])
    if not np.all(np.diff(ids) > 0) or not np.all(elapsed > 0):
        raise ValueError("Invalid dashboard timestamps or frame IDs")
    return {
        "frames": len(rows),
        "duration_s": elapsed.sum() / 1000,
        "receipt_fps": len(elapsed) * 1000 / elapsed.sum(),
        "max_receipt_gap_ms": elapsed.max(),
        "receipt_gaps_over_50ms": int((elapsed > 50).sum()),
        "reader_skips": int(rows[-1]["reader_skips_total"])
        - int(rows[0]["reader_skips_total"]),
        "gpu_step_samples": sum(bool(r["gpu_step_ms"]) for r in rows),
        "detections": sum(int(r["detections"]) for r in rows),
        "ms_p50_95_99": {
            k: np.percentile([float(r[k]) for r in rows], [50, 95, 99]).tolist()
            for k in ("latency_ms", "detector_ms")
        },
    }


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    p.add_argument("out", type=Path)
    args = p.parse_args()
    report = compare(args.folder)
    report["live"] = {
        f.stem: summarize(
            [
                json.loads(line)
                for line in f.read_text().splitlines()
                if line.startswith("{")
            ]
        )
        for f in sorted(args.folder.glob("brio*.jsonl"))
    }
    report["dashboard"] = {}
    for path in sorted(args.folder.glob("brio-dashboard-*.csv")):
        with path.open(newline="") as f:
            report["dashboard"][path.stem] = dashboard_window(list(csv.DictReader(f)))
    args.out.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
