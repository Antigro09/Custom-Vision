"""Aggregate numeric Brio dashboard samples, keeping the reversal control separate."""

import argparse
import csv
import json
import re
from pathlib import Path

import numpy as np

from scripts.jetson_v8_report import dashboard_window


def window(path):
    with path.open(newline="") as f:
        rows = list(csv.DictReader(f))
    info = dashboard_window(rows)
    if info["gpu_step_samples"] != len(rows):
        raise ValueError("Expected CUDA preprocessing throughout")
    info["ms_p50_95_99"]["gpu_step_ms"] = np.percentile(
        [float(r["gpu_step_ms"]) for r in rows], [50, 95, 99]
    ).tolist()
    return info


def report(root):
    # Fixed order of the four 13s sweep intervals. s1 and s4 use the original floor.
    sweep = [
        dict(min_mhz=mhz, **window(root / f"s{i}.csv"))
        for i, mhz in enumerate((306, 714, 1020, 306), start=1)
    ]
    repeat = [window(root / f"p{i}.csv") for i in range(1, 7)]
    pooled = []
    for i in range(1, 7):
        with (root / f"p{i}.csv").open(newline="") as f:
            pooled.extend(csv.DictReader(f))
    if len({r["frame_id"] for r in pooled}) != len(pooled):
        raise ValueError("Overlapping dashboard exports")
    thermal = (root / "preview.log").read_text()
    temps = [float(v) for v in re.findall(r"gpu@([0-9.]+)C", thermal)]
    power = [int(v) for v in re.findall(r"VDD_IN (\d+)mW", thermal)]
    parity, profiling = map(json.loads, (root / "parity.jsonl").read_text().splitlines())
    return {
        "scope": "Orin Nano Super, V8 FP16 level 2, Brio 720p dashboard, NT off",
        "sweep": sweep,
        "preview_min_mhz": 1020,
        "preview": repeat,
        "pooled_samples": len(pooled),
        "pooled_p50_95_99": {
            k: np.percentile([float(r[k]) for r in pooled], [50, 95, 99]).tolist()
            for k in ("gpu_step_ms", "latency_ms", "detector_ms", "processed_fps")
        },
        "preview_max_gpu_c": max(temps),
        "preview_mean_vdd_in_mw": float(np.mean(power)),
        "exact_output_replay": parity,
        "microbenchmark_ms_p50_95": {
            "720": profiling,
            "800": json.loads((root / "height800.jsonl").read_text()),
        },
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.write_text(json.dumps(report(args.folder), indent=2, allow_nan=False) + "\n")
