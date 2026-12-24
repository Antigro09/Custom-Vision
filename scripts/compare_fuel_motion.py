"""Compare V8, the frozen motion filter and optional causal Track assist offline."""

import argparse
import base64
import json
import os
from collections import Counter
from pathlib import Path

from custom_vision.driveway.assist import MotionConfirmation
from custom_vision.driveway.assisted_scene import AssistedScene
from custom_vision.driveway.crossings import assess, centers
from custom_vision.driveway.geometry import Plane, Scene
from custom_vision.driveway.session import html
from scripts.assist_scores import (
    ASSIST_PARENTS,
    check_robot_outputs,
    engine_pair,
    fast_indices,
    pooled_scores,
    score_boxes,
    score_close,
    score_extra,
    score_lead,
    sequences,
)
from scripts.check_fuel_replay import BASE_SHA
from scripts.joint_data import digest
from scripts.train_fuel_motion import V8, checked, frame


def replay_pair(clip, out, assist=None, *, shared=False, acceleration=False):
    data, jpeg, passes = checked(clip, out)
    candidate = out / "motion.onnx"
    meta = json.loads((clip / "manifest.json").read_text())
    plane = Plane(meta["plane"], meta["device"])
    if digest(V8) != BASE_SHA or json.loads(candidate.with_suffix(".json").read_text())[
        "training_sha256"
    ] != digest(out / "passes.json"):
        raise ValueError("Wrong reference or split for this export")
    models = {"v8": V8, "candidate": candidate}
    run = engine_pair(models, shared=shared)
    target = assist or out
    primary = "temporal" if assist else "candidate"
    keys = [*models, *ASSIST_PARENTS, "confirmed"] if assist else list(models)
    results = {key: {"frames": [], "passes": []} for key in keys}
    summary = {key: Counter() for key in keys}
    if acceleration:
        from scripts.compare_fuel_acceleration import (
            apply_forecasts,
            crossing_error,
            error_statistics,
        )

        stress = {key: ([], []) for key in keys}
    scenes = {key: Scene(plane, meta["drag"]) for key in models}
    if assist:
        close = json.loads((assist / "centers.json").read_text())
        assisted = {k: AssistedScene(plane, meta["drag"]) for k in ASSIST_PARENTS}
    for number, p in enumerate(passes, 1):
        if p["split"] != "test":
            continue
        if assist:
            verifier = MotionConfirmation()
            confirmed = AssistedScene(plane, meta["drag"])
        start = p["mark"] - 1 - 18
        tracks = {key: [] for key in keys}
        points = []
        first = len(results["v8"]["frames"])
        t0 = results["v8"]["frames"][-1]["t"] + 0.05 if first else 0
        for i in range(start, start + 37):
            t = data["frames"][i]["t"]
            offset = i - start - 18
            jpg = jpeg(i)
            points.append(
                centers(jpg) if acceleration or 2 <= abs(offset) <= 10 else []
            )
            hits, weak = run(frame(jpeg, i))
            states = {
                k: scene.update(t, hits[k], epoch=number) for k, scene in scenes.items()
            }
            matches = None
            if assist:
                for key, parent in ASSIST_PARENTS.items():
                    states[key] = assisted[key].update(
                        t, hits[parent], weak[parent], epoch=number
                    )
                    hits[key] = states[key].pop("detections")
                states["confirmed"] = confirmed.update(
                    t, verifier.update(t, hits), weak["v8"], epoch=number
                )
                hits["confirmed"] = states["confirmed"].pop("detections")
                check_robot_outputs(hits)
                if abs(offset) <= 1:
                    matches = score_close(summary, close[str(i)], hits)
            if str(i) in p["boxes"]:
                matches = score_boxes(
                    summary,
                    p["boxes"][str(i)],
                    hits,
                    fast_indices(p["boxes"], i, p["mark"] - 1),
                )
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
                if acceleration:
                    source = (
                        scenes[key].tracker
                        if key in scenes
                        else confirmed
                        if key == "confirmed"
                        else assisted[key]
                    )
                    before = f["tracks"]
                    apply_forecasts(f, source, t)
                    for old, new in zip(before, f["tracks"], strict=True):
                        new["prior_velocity"] = [old["vx"], old["vy"]]
                        new["prior_future"] = old["future"]
                if matches is not None:
                    f["matches"] = matches[key]
                if key == primary:
                    f["jpg"] = base64.b64encode(jpg).decode()
                tracks[key].append(f)
                if abs(offset) <= 1:
                    summary[key]["tight_frames"] += 1
                    summary[key]["tight_two_boxes"] += int(
                        sum(d["label"] == "fuel" for d in dets) == 2
                    )
        for key, subset in tracks.items():
            if acceleration:
                errors, signed = crossing_error(subset, points, plane)
                stress[key][0].extend(errors)
                stress[key][1].extend(signed)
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
        "shared_heads": shared,
        "passes": {k: v["passes"] for k, v in results.items()},
        "hashes": {k: digest(p) for k, p in models.items()},
    }
    if acceleration:
        pair["motionEstimates"] = True
        details["crossing_1s_cm"] = {
            key: error_statistics(*values) for key, values in stress.items()
        }
    if assist:
        pair["finetuned"] = results["candidate"]
        pair["combined"] = results["combined"]
        pair["confirmed"] = results["confirmed"]
        # Show the first scored difference, regardless of which version wins.
        for i, (a, b) in enumerate(
            zip(pair["frames"], pair["combined"]["frames"], strict=True)
        ):
            if a.get("matches") != b.get("matches"):
                pair["start"] = i
                break
        controls = sequences(clip.parent, assist, run)
        if (assist / "lead.json").exists():
            controls["lead"] = score_lead(
                assist / "lead.json", run, data, jpeg, passes[0]["mark"] - 19
            )
            details["pooled"] = pooled_scores(summary, controls)
            if (assist / "extra.json").exists():
                lead_length = (
                    controls["lead"]["scores"]["v8"]["frames"]
                    + controls["lead"]["excluded"]
                )
                details["extra"] = score_extra(
                    assist / "extra.json", run, data, jpeg, passes, lead_length
                )
                pair["extra"] = details["extra"]
        elif (assist / "extra.json").exists():
            raise ValueError("Need opening clip labels to verify disjoint frames")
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
        help="Private directory with centers.json and labels.json for comparing assisted detectors",
    )
    parser.add_argument(
        "--shared-heads",
        action="store_true",
        help="Get both score grids from the same motion network in one forward pass",
    )
    parser.add_argument(
        "--acceleration",
        action="store_true",
        help="Display signed acceleration and compare 1-second endpoints",
    )
    args = parser.parse_args()
    os.umask(0o077)
    replay_pair(
        args.clip,
        args.out,
        args.assist,
        shared=args.shared_heads,
        acceleration=args.acceleration,
    )
