"""Replay checked images through the real TensorRT app pipeline without NT or cameras."""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from custom_vision.objects import ObjectPipeline
from scripts.stage_v8 import PIN, sha

CLIPS = ("confirm", "motion", "occluded", "turn")
PANELS = ("replay", "challenge", *CLIPS)


def replay(settings, output, root=Path("data"), *, grouped=False):
    config = json.loads(settings.read_text())
    engine = Path(config["model_path"])
    meta = json.loads(engine.with_suffix(".json").read_text())
    if (
        meta["onnx_sha256"] != PIN
        or meta["engine_sha256"] != sha(engine)
        or config["backend"] != "tensorrt"
    ):
        raise ValueError("Wrong model")
    output.mkdir(exist_ok=False, parents=True)
    cv2.setNumThreads(1)
    for temporal in (True, False):
        pipeline = ObjectPipeline(
            dict(
                config, temporal_robots=temporal, group_fuel=grouped, cuda_preprocess=True
            )
        )
        try:
            warmup = np.zeros((720, 1280, 3), np.uint8)
            for i in range(20):
                pipeline.process(warmup, captured=i / 30)
            for panel in PANELS:
                if (panel in CLIPS) != temporal:
                    continue
                folder = root / ("joint-v8-" + panel)
                index = folder / "frames.json"
                records = json.loads(index.read_text())
                out = []
                for r in records:
                    path = (folder / r["file"]).resolve()
                    if (
                        not path.is_relative_to(root.resolve())
                        or sha(path) != r["sha256"]
                    ):
                        raise ValueError("Replay input mismatch")
                    im = cv2.imread(str(path))
                    if im is None or list(im.shape[1::-1]) != r["size"]:
                        raise ValueError("Wrong image size")
                    if temporal and r["start"]:
                        pipeline.robot_tracks.reset()
                    hits = pipeline.process(im, captured=r.get("stamp"))
                    out.append(
                        {
                            "sha256": r["sha256"],
                            "hits": hits,
                            "ms": pipeline.last_timings["total_ms"],
                            "cuda": pipeline.last_timings.get("cuda_preprocess", False),
                        }
                    )
                result = {
                    "panel": panel,
                    "reference": sha(index),
                    "engine": sha(engine),
                    "model": PIN,
                    "temporal": temporal,
                    "grouped": grouped,
                    "rows": out,
                }
                (output / (panel + ".json")).write_text(
                    json.dumps(result, allow_nan=False)
                )
                print(
                    panel,
                    len(out),
                    np.percentile([a["ms"] for a in out], [50, 95]),
                    flush=True,
                )
        finally:
            pipeline.close()


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("settings", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--grouped", action="store_true")
    args = p.parse_args()
    replay(args.settings, args.output, grouped=args.grouped)
