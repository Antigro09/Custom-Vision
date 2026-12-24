"""Replay the final two-ball passes through V8 and one frozen FUEL candidate."""

import argparse
import base64
import json
import os
from collections import Counter
from pathlib import Path

import numpy as np

from custom_vision.driveway.crossings import assess, centers
from custom_vision.driveway.geometry import Plane, Scene
from custom_vision.driveway.session import html
from custom_vision.objects import _RGBTensorPacker, letterbox
from scripts.check_fuel_replay import BASE_SHA, compare
from scripts.compare_joint import SIZE, load_engine
from scripts.joint_data import NAMES, digest
from scripts.train_fuel_motion import V8, checked, frame


def replay_pair(clip, out):
    data, jpeg, passes = checked(clip, out)
    candidate = out / "motion.onnx"
    meta = json.loads((clip / "manifest.json").read_text())
    plane = Plane(meta["plane"], meta["device"])
    if digest(V8) != BASE_SHA or json.loads(candidate.with_suffix(".json").read_text())[
        "training_sha256"
    ] != digest(out / "passes.json"):
        raise ValueError("Wrong reference or split for this export")
    models = {"v8": V8, "candidate": candidate}
    engines = {name: load_engine(p, NAMES) for name, p in models.items()}
    pack = _RGBTensorPacker((SIZE, SIZE), np.float32)
    results = {key: {"frames": [], "passes": []} for key in engines}
    summary = {key: Counter() for key in engines}
    scenes = {key: Scene(plane, meta["drag"]) for key in models}
    for number, p in enumerate(passes, 1):
        if p["split"] != "test":
            continue
        start = p["mark"] - 1 - 18
        tracks = {key: [] for key in models}
        points = []
        first = len(results["v8"]["frames"])
        t0 = results["v8"]["frames"][-1]["t"] + 0.05 if first else 0
        for i in range(start, start + 37):
            t = data["frames"][i]["t"]
            offset = i - start - 18
            jpg = jpeg(i)
            points.append(centers(jpg) if 2 <= abs(offset) <= 10 else [])
            padded, trans = letterbox(frame(jpeg, i), SIZE)
            batch = pack.pack(padded)
            hits = {key: run(batch, trans) for key, run in engines.items()}
            for key, dets in hits.items():
                f = dict(
                    t=t0 + t - data["frames"][start]["t"],
                    sourceTime=t,
                    offset=offset,
                    passIndex=len(results[key]["passes"]),
                    sourceFrame=i + 1,
                    link="off",
                    detections=dets,
                    **scenes[key].update(t, dets, epoch=number),
                )
                if key == "candidate":
                    f["jpg"] = base64.b64encode(jpg).decode()
                tracks[key].append(f)
                if abs(offset) <= 1:
                    summary[key]["tight_frames"] += 1
                    summary[key]["tight_two_boxes"] += int(
                        sum(d["label"] == "fuel" for d in dets) == 2
                    )
            if str(i) in p["boxes"]:
                truth = [{"label": "fuel", "bbox_xyxy": b} for b in p["boxes"][str(i)]]
                for _, key, stats in compare({"truth": truth, "known": ["fuel"]}, hits):
                    if key in summary:
                        summary[key].update(stats)
                        summary[key]["both"] += int(stats["tp"] == 2)
        for key, subset in tracks.items():
            report = assess(subset, points, plane)
            report.update(number=number, start=first, middle=first + 18, end=first + 36)
            results[key]["passes"].append(report)
            results[key]["frames"].extend(subset)
            summary[key].update({k: report[k] for k in ("n", "seen", "coast")})
            summary[key]["paths_kept"] += sum(
                l["status"] == "kept" for l in report["lanes"]
            )
    pair = dict(
        title="FUEL motion replay",
        mode="Stationary",
        source="Motion trial · offline",
        **results["candidate"],
        start=results["candidate"]["passes"][0]["middle"] - 4,
        baseline=results["v8"],
        scores=summary,
    )
    with (out / "Inspector.html").open("x") as f:
        f.write(html(pair))
    details = {
        "scores": summary,
        "passes": {k: v["passes"] for k, v in results.items()},
        "hashes": {k: digest(p) for k, p in models.items()},
    }
    with (out / "crossings.json").open("x") as f:
        json.dump(details, f, indent=2, allow_nan=False)
    print(json.dumps(summary))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("clip", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    os.umask(0o077)
    replay_pair(args.clip, args.out)
