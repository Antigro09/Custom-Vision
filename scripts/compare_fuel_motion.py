"""Compare V8, the frozen motion filter and optional causal Track assist offline."""

import argparse
import base64
import json
import os
from collections import Counter
from pathlib import Path

from custom_vision.driveway.assisted_scene import AssistedScene
from custom_vision.driveway.crossings import assess, centers
from custom_vision.driveway.geometry import Plane, Scene
from custom_vision.driveway.session import html
from scripts.assist_scores import (
    engine_pair,
    fast_indices,
    score_boxes,
    score_close,
    score_lead,
    sequences,
)
from scripts.check_fuel_replay import BASE_SHA
from scripts.joint_data import digest
from scripts.train_fuel_motion import V8, checked, frame


def replay_pair(clip, out, assist=None):
    data, jpeg, passes = checked(clip, out)
    candidate = out / "motion.onnx"
    meta = json.loads((clip / "manifest.json").read_text())
    plane = Plane(meta["plane"], meta["device"])
    if digest(V8) != BASE_SHA or json.loads(candidate.with_suffix(".json").read_text())[
        "training_sha256"
    ] != digest(out / "passes.json"):
        raise ValueError("Wrong reference or split for this export")
    models = {"v8": V8, "candidate": candidate}
    run = engine_pair(models)
    target = assist or out
    primary = "temporal" if assist else "candidate"
    keys = [*models, "temporal"] if assist else list(models)
    results = {key: {"frames": [], "passes": []} for key in keys}
    summary = {key: Counter() for key in keys}
    scenes = {key: Scene(plane, meta["drag"]) for key in models}
    if assist:
        close = json.loads((assist / "centers.json").read_text())
        temporal = AssistedScene(plane, meta["drag"])
    for number, p in enumerate(passes, 1):
        if p["split"] != "test":
            continue
        start = p["mark"] - 1 - 18
        tracks = {key: [] for key in keys}
        points = []
        first = len(results["v8"]["frames"])
        t0 = results["v8"]["frames"][-1]["t"] + 0.05 if first else 0
        for i in range(start, start + 37):
            t = data["frames"][i]["t"]
            offset = i - start - 18
            jpg = jpeg(i)
            points.append(centers(jpg) if 2 <= abs(offset) <= 10 else [])
            hits, weak = run(frame(jpeg, i))
            states = {
                k: scene.update(t, hits[k], epoch=number) for k, scene in scenes.items()
            }
            if assist:
                states["temporal"] = temporal.update(t, hits["v8"], weak, epoch=number)
                hits["temporal"] = states["temporal"].pop("detections")
                if abs(offset) <= 1:
                    score_close(summary, close[str(i)], hits)
            for key, dets in hits.items():
                f = dict(
                    t=t0 + t - data["frames"][start]["t"],
                    sourceTime=t,
                    offset=offset,
                    passIndex=len(results[key]["passes"]),
                    sourceFrame=i + 1,
                    link="off",
                    detections=dets,
                    **states[key],
                )
                if key == primary:
                    f["jpg"] = base64.b64encode(jpg).decode()
                tracks[key].append(f)
                if abs(offset) <= 1:
                    summary[key]["tight_frames"] += 1
                    summary[key]["tight_two_boxes"] += int(
                        sum(d["label"] == "fuel" for d in dets) == 2
                    )
            if str(i) in p["boxes"]:
                score_boxes(
                    summary,
                    p["boxes"][str(i)],
                    hits,
                    fast_indices(p["boxes"], i, p["mark"] - 1),
                )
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
        **results[primary],
        start=results[primary]["passes"][0]["middle"] - 4,
        baseline=results["v8"],
        scores=summary,
    )
    details = {
        "scores": summary,
        "passes": {k: v["passes"] for k, v in results.items()},
        "hashes": {k: digest(p) for k, p in models.items()},
    }
    if assist:
        pair["finetuned"] = results["candidate"]
        # Open on an example where the baseline and trial both lost an ID.
        # The complete score table always includes every reviewed test pass.
        for old, trial, new in zip(
            results["v8"]["passes"],
            results["candidate"]["passes"],
            results["temporal"]["passes"],
            strict=True,
        ):
            if any(
                a["status"] == b["status"] == "changed" and c["status"] == "kept"
                for a, b, c in zip(
                    old["lanes"], trial["lanes"], new["lanes"], strict=True
                )
            ):
                pair["start"] = new["middle"] + 2
                break
        controls = sequences(clip.parent, assist, run)
        if (assist / "lead.json").exists():
            controls["lead"] = score_lead(
                assist / "lead.json", run, data, jpeg, passes[0]["mark"] - 19
            )
        details["controls"] = controls
        pair["controls"] = {k: v for k, v in controls.items() if k != "sha256"}
    with (target / "Inspector.html").open("x") as f:
        f.write(html(pair))
    with (target / "crossings.json").open("x") as f:
        json.dump(details, f, indent=2, allow_nan=False)
    print(json.dumps(summary))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("clip", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument(
        "--assist",
        type=Path,
        help="Private directory with centers.json and labels.json for three-way scoring",
    )
    args = parser.parse_args()
    os.umask(0o077)
    replay_pair(args.clip, args.out, args.assist)
