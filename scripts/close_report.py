"""Verify matched replay inputs and export only aggregate V5/V6 metrics for Git."""

import json
from pathlib import Path

from scripts.close_viewer import load
from scripts.compare_close import (
    NEW,
    REF_HASH,
    RESULT,
    ROOT,
    fuel,
    new_views,
    prior,
    score,
)
from scripts.joint_data import digest
from scripts.train_close import MODEL, OLD


def read(path):
    return json.loads(path.read_text())


def verify(folder, paths, inputs, *, version="v6"):
    info, frames = load(folder)
    if (
        info["sha256"] != paths
        or info["frames"] != len(frames)
        or info["reference"] != REF_HASH
        or info["confidence"] != 0.25
        or info["iou"] != 0.5
        or info["nms"] != 0.45
    ):
        raise ValueError("Unmatched model, threshold or input set")
    for r, (_, anchor) in zip(frames, inputs, strict=True):
        if (
            not r["same_raw"]
            or not r["same_fuel"]
            or any(fuel(r["v5"]) != fuel(r[k]) for k in paths)
            or any(
                r[k] != anchor[k] for k in ("size", "truth", "group", "sha256", "known")
            )
            or ("v5" in anchor and anchor["v5"] != r["v5"])
        ):
            raise ValueError("Frame drift or FUEL regression")
    panels = score(frames, paths)
    if any(v != info["panels"][k] for k, v in panels.items()):
        raise ValueError("Mismatched comparison totals")
    runtime = {}
    for suffix in ("", "-grouped"):
        run = read(folder / f"runtime-{version}-opencv_onnx{suffix}.json")
        if (
            run["model_sha256"] != paths[version]
            or run["reference_sha256"] != info["frames_sha256"]
            or run["frames"] != len(frames)
            or run["group_fuel"] != bool(suffix)
            or run["different_frames"]
            or run["matched_frames"] != len(frames)
        ):
            raise ValueError("Runtime verification failed")
        runtime["grouped" if suffix else "individual"] = {
            "matched": run["matched_frames"],
            **run["totals"],
        }
    return {
        "frames": len(frames),
        "frames_sha256": info["frames_sha256"],
        "identical_fuel_and_geometry": len(frames),
        "desktop_forward_decode_ms_p50_p95": info["desktop_ms"],
        "opencv": runtime,
        "panels": panels,
    }


def report():
    paths = {"v5": digest(OLD / "last.onnx"), "v6": digest(MODEL / "last.onnx")}
    historical = verify(RESULT, paths, prior())
    pano = verify(ROOT / "joint-v6-360", paths, new_views())
    stress = read(RESULT / "stress.json")
    if (
        historical["frames"] != 1843
        or pano["frames"] != 70
        or stress["sha256"] != paths
        or stress["identical_raw_and_fuel"] != 2028
        or set(stress["trials"])
        != {"brightness_60pct", "horizontal_3px", "horizontal_7px"}
    ):
        raise ValueError("Incomplete comparison")
    historical["panels"] = {
        k: historical["panels"][k]
        for k in (
            "expanded",
            "fourteen_matches",
            "post_calibration",
            "bare-base-v5",
            "practice-mixed-v5",
            "broadcast",
            "color_practice",
        )
    }
    pano["panels"] = {k: pano["panels"][k] for k in ("panorama", *NEW)}
    return {
        "sha256": paths,
        "confidence": 0.25,
        "nms": 0.45,
        "iou": 0.5,
        "training_views": read(MODEL / "training.json")["training_views"],
        "historical_used_for_tuning": historical,
        "held_out_camera_same_matches": pano,
        "synthetic_stress": stress,
    }


if __name__ == "__main__":
    Path("docs/benchmarks/joint-v6.json").write_text(
        json.dumps(report(), indent=2, allow_nan=False) + "\n"
    )
