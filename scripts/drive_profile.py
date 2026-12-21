"""Ablate the spatial rules independently of history on unordered photographs."""

import json

import cv2
import numpy as np

from custom_vision.objects import _RGBTensorPacker, decode_yolo_output, letterbox
from custom_vision.robot_tracks import RobotTracks, prepare
from scripts.close_viewer import load
from scripts.compare_close import ROOT, fuel, score
from scripts.compare_drive import FROZEN, HOLD, PATHS, REPLAY, verify_models
from scripts.compare_joint import SIZE, load_engine
from scripts.joint_data import NAMES, digest


def still(folder, out):
    verify_models()
    report, rows = load(folder)
    if report["sha256"] != FROZEN:
        raise ValueError("Model mismatch")
    out.mkdir(exist_ok=False)
    cv2.setNumThreads(1)
    engines = {k: load_engine(p, NAMES, raw=True) for k, p in PATHS.items()}
    packer = _RGBTensorPacker((SIZE, SIZE), np.float32)
    for i, r in enumerate(rows):
        path = (folder / r["file"]).resolve()
        if not path.is_relative_to(ROOT.resolve()) or digest(path) != r["sha256"]:
            raise ValueError("Wrong input")
        padded, t = letterbox(cv2.imread(str(path)), SIZE)
        batch = packer.pack(padded)
        for k, engine in engines.items():
            raw = engine(batch, t)
            hits = decode_yolo_output(raw, NAMES, t, 0.25, 0.45)
            if [
                {a: h[a] for a in ("label", "confidence", "bbox_xyxy")} for h in hits
            ] != r[k]:
                raise ValueError("Raw predictions changed")
            tracker = RobotTracks()
            weak = tracker.weak_candidates(raw, t)
            result = tracker.update(hits, weak, 0.0, tuple(r["size"]))
            if fuel(result) != fuel(r["v5"]) or any(
                h.get("temporal_recovery") for h in result
            ):
                raise ValueError("Unordered replay drift")
            r[k + "_spatial"] = prepare(hits, weak, r["size"])
            if [h["bbox_xyxy"] for h in result] != [
                h["bbox_xyxy"] for h in r[k + "_spatial"]
            ]:
                raise ValueError("Cold start")
        if i % 250 == 0:
            print(i, flush=True)
    verify_models()
    f = out / "frames.json"
    f.write_text(json.dumps(rows, allow_nan=False))
    panels = score(rows, list(PATHS) + [k + "_spatial" for k in PATHS])
    (out / "scores.json").write_text(
        json.dumps(
            {
                "sha256": FROZEN,
                "frames_sha256": digest(f),
                "frames": len(rows),
                "panels": panels,
            },
            indent=2,
            allow_nan=False,
        )
        + "\n"
    )
    for n in ["expanded", "panorama", "bare-base-v5", "maryward", "champs-practice"]:
        if n in panels:
            print(
                n,
                [
                    (k, v["tp"], v["fp"])
                    for k, v in panels[n]["robot"]["models"].items()
                ],
            )


SPATIAL = ROOT / "joint-v7-spatial"
SNAPS = ROOT / "joint-v7-snapshots"
if __name__ == "__main__":
    still(HOLD, SNAPS)
    still(REPLAY, SPATIAL)
