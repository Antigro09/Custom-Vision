"""Reproduce the private V5 robot head and its grouped development checks."""

from __future__ import annotations

import argparse
import json
import platform
from collections import Counter
from dataclasses import asdict
from pathlib import Path

import cv2
import numpy as np

from custom_vision.objects import _RGBTensorPacker, decode_yolo_output, letterbox
from scripts.compare_joint import SIZE
from scripts.joint_data import NAMES, digest, local
from scripts.robot_export import apply_head, combine
from scripts.robot_features import check_cache
from scripts.robot_fit import (
    FIELD_DEV,
    MOUNT_DEV,
    TRAIN,
    Recipe,
    data,
    decoded,
    entries,
    fit,
    guarded_output,
    predict,
    prior_weights,
)
from scripts.robot_sources import manifest_hashes, verify_inputs
from scripts.train_mounted import BASE, DEV_GROUP, PARENT, parent

# Values in robot-logit units, at strides 8/16/32. No per-camera thresholds.
OFFSETS = (-1.2, -0.9, -1.5)
RECIPES = (Recipe(),)
MIX = (1.0,)


def summarize(rows, shift=0.0):
    total = Counter()
    for row in rows:
        total.update(decoded(row, (shift,) * 3))
    return dict(total)


def grouped_fit(groups, mounted, coefficients, *, collect=None, refine=None):
    """Rotate the held camera group. The Jackson fold fits all trainable groups."""
    dev_groups = sorted({r[0] for r in mounted})
    if (
        DEV_GROUP in groups
        or DEV_GROUP not in dev_groups
        or set(dev_groups) - {DEV_GROUP} - groups.keys()
    ):
        raise ValueError("Missing or crossed development group")
    predictions = []
    folds = {}
    final = None
    for held in dev_groups:
        models = [fit(groups, r, exclude=(held,)) for r in RECIPES]
        weights = combine(models, MIX, OFFSETS)
        if refine is not None:
            weights = refine(weights, held)
        rows = predict(
            weights, [r for r in mounted if r[0] == held], coefficients=coefficients
        )
        predictions.extend(rows)
        folds[held] = summarize(rows)
        print("Fold", held, folds[held], flush=True)
        # Jackson has no contribution to training, including normalization.
        if held == DEV_GROUP:
            final = weights
    if collect is not None:
        collect.extend(predictions)
    return final, {
        "groups": folds,
        "mounted": summarize(predictions),
        "sensitivity": [
            {"shift": shift, "counts": summarize(predictions, shift)}
            for shift in (-0.2, -0.1, 0.1, 0.2)
        ],
    }


def verify_export(graph, root, cache, rows):
    """Compare the new ONNX branch with its full-precision preview on development only."""
    import onnxruntime as ort

    opt = ort.SessionOptions()
    opt.intra_op_num_threads = 4
    opt.inter_op_num_threads = 1
    opt.add_session_config_entry("session.intra_op.allow_spinning", "0")
    binary = graph.SerializeToString()
    engine = ort.InferenceSession(binary, opt, providers=["CPUExecutionProvider"])
    name = engine.get_inputs()[0].name
    net = cv2.dnn.readNetFromONNX(np.frombuffer(binary, dtype=np.uint8))
    packer = _RGBTensorPacker((SIZE, SIZE), np.float32)
    images = (local(root, r["image"]) for k in FIELD_DEV for _, r in entries(cache, k))
    max_error = 0.0
    checked = 0
    cv_frames = 0
    for i, (path, (_, trans, _, raw, score)) in enumerate(
        zip(images, rows, strict=True)
    ):
        padded, t = letterbox(cv2.imread(str(path)), SIZE)
        if t != trans:
            raise ValueError("Preview transform mismatch")
        batch = packer.pack(padded)
        actual = engine.run(None, {name: batch})[0]
        preview = guarded_output(raw, score)
        error = float(np.abs(actual[0, 5] - preview[0, 5]).max())
        if (
            not np.isfinite(actual).all()
            or not np.array_equal(actual[:, :5], preview[:, :5])
            or error > 1e-5
        ):
            raise ValueError(f"ONNX output mismatch at {path}: {error}")
        if not np.array_equal(actual[0, 5] >= 0.25, preview[0, 5] >= 0.25):
            raise ValueError(f"Robot confidence cutoff changed on export at {path}")
        if i % 11 == 0:
            net.setInput(batch)
            other = net.forward()
            if other.shape != actual.shape or not np.isfinite(other).all():
                raise ValueError(f"OpenCV output mismatch at {path}")
            a, b = (
                decode_yolo_output(v, NAMES, t, 0.25, 0.45) for v in (actual, other)
            )
            if len(a) != len(b) or any(
                x["label"] != y["label"]
                or abs(x["confidence"] - y["confidence"]) > 0.001
                or not np.allclose(x["bbox_xyxy"], y["bbox_xyxy"], atol=0.1, rtol=0.0)
                for x, y in zip(a, b, strict=True)
            ):
                raise ValueError(f"Decoded OpenCV mismatch at {path}")
            cv_frames += 1
        max_error = max(error, max_error)
        checked += 1
    if not checked:
        raise ValueError("No development comparisons")
    return {
        "ort_frames": checked,
        "opencv_frames": cv_frames,
        "max_robot_score_error": max_error,
    }


def train(root, cache, base, out):
    import onnx
    import onnxruntime
    import torch

    if out.exists():
        raise FileExistsError(out)
    cv2.setNumThreads(1)
    torch.set_num_threads(2)
    coefficients = prior_weights(parent(base))
    hashes = manifest_hashes(root)
    splits = verify_inputs(root)
    verified = check_cache(root, cache, splits)
    print("Input manifests and cache checked", flush=True)
    groups = data(cache, TRAIN, train=True)
    mounted = data(cache, MOUNT_DEV, train=False)
    weights, dev = grouped_fit(groups, mounted, coefficients)
    field = predict(
        weights, data(cache, FIELD_DEV, train=False), coefficients=coefficients
    )
    dev.update({k: summarize(r for r in field if r[0] == k) for k in FIELD_DEV})
    graph = apply_head(parent(base), weights)
    onnx.checker.check_model(graph)
    export = verify_export(graph, root, cache, field)
    if manifest_hashes(root) != hashes:
        raise ValueError("Input manifests changed during training")
    summary = {
        "inputs": hashes,
        "cache": verified,
        "training_views": sum(verified[k]["views"] for k in TRAIN),
        "sources": {k: Counter(r[2] for r in v) for k, v in splits.items()},
        "recipes": [asdict(r) for r in RECIPES],
        "mix": MIX,
        "offsets": OFFSETS,
        "development": dev,
        "export": export,
        "software": {
            "python": platform.python_version(),
            "platform": platform.machine(),
            "torch": torch.__version__,
            "numpy": np.__version__,
            "onnx": onnx.__version__,
            "runtime": onnxruntime.__version__,
            "opencv": cv2.__version__,
        },
    }
    out.mkdir(parents=True, exist_ok=False)
    target = out / "last.onnx"
    onnx.save(graph, target)
    np.savez(out / "update.npz", **weights)
    (out / "training.json").write_text(
        json.dumps(summary, indent=2, allow_nan=False) + "\n"
    )
    meta = json.loads(base.with_suffix(".json").read_text())
    meta.update(
        model_path=str(target.resolve()),
        parent_onnx_sha256=PARENT,
        onnx_sha256=digest(target),
        weights_sha256=digest(out / "update.npz"),
        training_sha256=digest(out / "training.json"),
        weights_format="robot_residual_v5_npz",
        fuel_guard_threshold=0.25,
        note="Private single-pass candidate. Reconstruct with robot_export.apply_head and update.npz.",
    )
    target.with_suffix(".json").write_text(json.dumps(meta, indent=2) + "\n")
    print("Mounted development", dev["mounted"])
    print("Export", export, meta["onnx_sha256"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path("data"))
    parser.add_argument("--cache", type=Path, default=Path("data/v5-release-cache"))
    parser.add_argument("--base", type=Path, default=BASE)
    parser.add_argument("--out", type=Path, required=True)
    a = parser.parse_args()
    train(a.root, a.cache, a.base, a.out)
