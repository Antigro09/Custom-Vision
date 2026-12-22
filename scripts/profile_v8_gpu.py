"""Measure the actual graph and isolate staging and CUDA resize on a Jetson."""

import argparse
import ctypes as ct
import json
import time
from pathlib import Path

import cv2
import numpy as np

from custom_vision.objects import ObjectPipeline
from scripts.replay_jetson_v8 import CLIPS
from scripts.stage_v8 import PIN, sha


def sample(engine, image, count):
    # Record both ends on the inference stream. Batched launches reduce host jitter.
    gpu, stream, pre = engine._cuda, engine._stream, engine._preprocessor
    lib = gpu.lib
    ptr = ct.c_void_p
    for name, args in (
        ("cudaEventCreate", [ct.POINTER(ptr)]),
        ("cudaEventRecord", [ptr, ptr]),
        ("cudaEventElapsedTime", [ct.POINTER(ct.c_float), ptr, ptr]),
        ("cudaEventDestroy", [ptr]),
    ):
        f = getattr(lib, name)
        f.argtypes, f.restype = args, ct.c_int
    t0, t1 = ptr(), ptr()
    elapsed = ct.c_float()

    def measure(call, repeats):
        gpu.check(lib.cudaEventRecord(t0, stream), "start profile")
        for _ in range(repeats):
            call()
        gpu.check(lib.cudaEventRecord(t1, stream), "end profile")
        gpu.check(lib.cudaStreamSynchronize(stream), "wait for measurements")
        gpu.check(lib.cudaEventElapsedTime(ct.byref(elapsed), t0, t1), "read elapsed")
        return elapsed.value / repeats

    def graph():
        gpu.check(lib.cudaGraphLaunch(pre.plan, stream), "run inference graph")

    samples = []
    try:
        for event in (t0, t1):
            gpu.check(lib.cudaEventCreate(ct.byref(event)), "create timing event")
        for i in range(count + 8):
            start = time.perf_counter()
            np.copyto(pre.staging, image)
            copy = (time.perf_counter() - start) * 1e3
            resize = measure(pre._pack, 16)
            total = measure(graph, 1)
            engine.infer(image, preprocess=True, decoder=lambda _: None)
            if i >= 8:
                samples.append([copy, resize, total, engine.last_timings["inference_ms"]])
    finally:
        for event in (t0, t1):
            if event.value:
                lib.cudaEventDestroy(event)
    return dict(zip(("stage", "pack", "graph", "host_total"),
                    np.percentile(samples, [50, 95], axis=0).T.tolist()))


def verify(config, results, root=Path("data")):
    """Exact equality to previously captured grouped TensorRT output, including IDs."""
    checks = {}
    model = sha(Path(config["model_path"]))
    # Reset clears active tracks but IDs keep increasing for the pipeline lifetime.
    # Match the original panel order and reuse one tracker across all video panels.
    for temporal in (True, False):
        pipeline = ObjectPipeline(dict(config, cuda_preprocess=True,
                                       group_fuel=True, temporal_robots=temporal))
        try:
            for panel in (CLIPS if temporal else ("replay",)):
                ref = json.loads((results / "grouped" / (panel + ".json")).read_text())
                folder = root / ("joint-v8-" + panel)
                index = folder / "frames.json"
                if (not ref["grouped"] or ref["engine"] != model or ref["model"] != PIN
                        or ref["temporal"] != temporal or ref["reference"] != sha(index)):
                    raise ValueError("Expected original grouped results from the same engine")
                frames = boxes = 0
                for src, row in zip(json.loads(index.read_text()), ref["rows"], strict=True):
                    if not temporal and not row["cuda"]:
                        continue  # Match the live 720p CUDA camera path on stills.
                    image = (folder / src["file"]).resolve()
                    if (not image.is_relative_to(root.resolve())
                            or sha(image) != row["sha256"] or row["sha256"] != src["sha256"]):
                        raise ValueError("Replay source changed")
                    if temporal and src["start"]:
                        pipeline.robot_tracks.reset()
                    hits = pipeline.process(cv2.imread(str(image)), captured=src.get("stamp"))
                    if (json.loads(json.dumps(hits, allow_nan=False)) != row["hits"]
                            or pipeline.last_timings.get("cuda_preprocess", False) != row["cuda"]):
                        raise ValueError(f"Output changed on {panel} at frame {frames}")
                    frames += 1
                    boxes += len(hits)
                if not frames:
                    raise ValueError(f"No matching inputs in {panel}")
                checks[panel] = dict(frames=frames, detections=boxes)
        finally:
            pipeline.close()
    return checks


def profile(path, height, count, results=None):
    config = json.loads(path.read_text())
    model = Path(config["model_path"])
    meta = json.loads(model.with_suffix(".json").read_text())
    if meta["onnx_sha256"] != PIN or meta["engine_sha256"] != sha(model):
        raise ValueError("Wrong V8 model or engine")
    cv2.setNumThreads(1)
    if count <= 0:
        raise ValueError("Expected a positive sample count")
    if results is not None:
        print(json.dumps(verify(config, results)), flush=True)
    camera = {"width": 1280, "height": height}
    pipeline = ObjectPipeline(dict(config, cuda_preprocess=True), camera=camera)
    try:
        image = np.random.default_rng(1086).integers(0, 256, (height, 1280, 3), np.uint8)
        print(json.dumps(sample(pipeline._model, image, count)))
    finally:
        pipeline.close()


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("settings", type=Path)
    p.add_argument("--height", type=int, choices=[720, 800], default=720)
    p.add_argument("--count", type=int, default=80)
    p.add_argument("--check-results", type=Path)
    args = p.parse_args()
    profile(args.settings, args.height, args.count, args.check_results)
