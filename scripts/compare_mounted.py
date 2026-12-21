"""Matched private V2/V3 and optional V4 replay with a frame-level FUEL regression check."""

import argparse
import json
import os
import time
from collections import Counter, defaultdict
from pathlib import Path

import cv2
import numpy as np

from custom_vision.objects import _RGBTensorPacker, decode_yolo_output, letterbox
from scripts.compare_joint import SIZE, boxes, cases, counts, load_engine
from scripts.joint_data import NAMES, digest
from scripts.train_mounted import (
    BASE,
    PARENT,
    apply_update,
    overlaps,
    parent,
    partition,
)


def validate_model(base, model, root):
    """Enforce the parent, splits, frozen rows and exact guarded graph."""
    meta = json.loads(model.with_suffix(".json").read_text())
    update = model.with_name("update.npy")
    train = json.loads(model.with_name("training.json").read_text())
    if meta["parent_onnx_sha256"] != PARENT or digest(update) != meta["weights_sha256"]:
        raise ValueError("Candidate lineage mismatch")
    for name, expected in train["manifests"].items():
        if digest(root / name / "approved.json") != expected:
            raise ValueError(f"Manifest changed since fit: {name}")
    graph = apply_update(parent(base), np.load(update, allow_pickle=False))
    if graph.SerializeToString() != model.read_bytes():
        raise ValueError("Changes outside the declared robot update")


def dataset(root, out, extra):
    splits = partition(root, extra)
    yield from cases(root, root / "joint-v2", out, ["mounted-extra-v2", "mixed-v2"])
    for path, rows, _ in splits["test"]:
        yield (
            path.parent.parent.name,
            path,
            boxes(rows, cv2.imread(str(path)).shape),
            NAMES,
        )


def same_fuel(record):
    # A changed robot score can still win class selection over a frozen FUEL score.
    def detections(key):
        return sorted(
            (d["bbox_xyxy"], d["confidence"])
            for d in record[key]
            if d["label"] == "fuel"
        )

    return all(detections("v2") == detections(n) for n in ("v3", "v4") if n in record)


def coverage(raw, trans, truth):
    """Optimistic localization ceiling, ignoring duplicates, NMS and confidence."""
    xy, wh = raw[0, :2].T, raw[0, 2:4].T
    coords = trans.restore_boxes(np.c_[xy - wh / 2, xy + wh / 2])
    eligible = (raw[0, 4] < 0.25) | (raw[0, 5] > raw[0, 4])
    result = Counter()
    for box in truth:
        if box["label"] != "robot":
            continue
        potential = overlaps(coords, [box["bbox_xyxy"]]) >= 0.5
        result["robots"] += 1
        result["localized"] += int(potential.any())
        result["eligible"] += int((potential & eligible).any())
    return result


def compare(base, model, root, out, v4=None, extra=()):
    frozen = {n: digest(root / n / "approved.json") for n in extra}
    validate_model(base, model, root)
    cv2.setNumThreads(1)
    models = {"v2": base, "v3": model}
    if v4:
        validate_model(base, v4, root)
        models["v4"] = v4
    engines = {
        name: load_engine(path, NAMES, raw=True) for name, path in models.items()
    }
    out.mkdir(exist_ok=False, parents=True)
    packer = _RGBTensorPacker((SIZE, SIZE), np.float32)
    times = defaultdict(list)
    ceiling = defaultdict(Counter)
    totals = defaultdict(lambda: defaultdict(lambda: defaultdict(Counter)))
    frames = []
    names = list(models)
    for index, (group, path, truth, known) in enumerate(dataset(root, out, extra)):
        im = cv2.imread(str(path))
        padded, trans = letterbox(im, SIZE)
        batch = packer.pack(padded)
        if not index:
            for _ in range(6):
                for engine in engines.values():
                    engine(batch, trans)
        record = {
            "group": group,
            "file": os.path.relpath(path, out),
            "size": list(im.shape[1::-1]),
            "known": known,
            "truth": truth,
            "sha256": digest(path),
        }
        raw = {}
        for name in names:
            start = time.perf_counter()
            raw[name] = engines[name](batch, trans)
            hits = decode_yolo_output(raw[name], NAMES, trans, 0.25, 0.45)
            times[name].append(1000 * (time.perf_counter() - start))
            record[name] = [
                {k: hit[k] for k in ("label", "bbox_xyxy", "confidence")}
                for hit in hits
            ]
            for label in known:
                totals[group][label][name].update(
                    counts(
                        [d["bbox_xyxy"] for d in truth if d["label"] == label],
                        [d for d in hits if d["label"] == label],
                        im.shape,
                    )
                )
        record["same_raw"] = all(
            np.array_equal(raw["v2"][:, :5], raw[n][:, :5]) for n in models if n != "v2"
        )
        record["same_fuel"] = same_fuel(record)
        ceiling[group].update(coverage(raw["v2"], trans, truth))
        frames.append(record)
        names.append(names.pop(0))
    if any(digest(root / n / "approved.json") != value for n, value in frozen.items()):
        raise ValueError("Labels changed during evaluation. Repeat with frozen inputs.")
    summary = {
        "sha256": {key: digest(p) for key, p in models.items()},
        "frames": len(frames),
        "extra_manifests": frozen,
        "confidence": 0.25,
        "nms": 0.45,
        "iou": 0.5,
        "desktop_forward_decode_ms": {
            k: dict(
                zip(("p50", "p95"), np.percentile(v, [50, 95]).tolist(), strict=True)
            )
            for k, v in times.items()
        },
        "groups": totals,
        "robot_candidate_coverage": ceiling,
        "identical_raw": sum(r["same_raw"] for r in frames),
        "identical_fuel": sum(r["same_fuel"] for r in frames),
    }
    (out / "scores.json").write_text(
        json.dumps(summary, indent=2, allow_nan=False) + "\n"
    )
    (out / "frames.json").write_text(json.dumps(frames, allow_nan=False) + "\n")
    print(summary["desktop_forward_decode_ms"])
    for group, classes in totals.items():
        for label, r in classes.items():
            print(
                group,
                label,
                *(
                    f"{n} {r[n]['tp']} TP {r[n]['fp']} FP {r[n]['fn']} FN"
                    for n in models
                ),
            )
    if summary["identical_raw"] != len(frames) or summary["identical_fuel"] != len(
        frames
    ):
        raise ValueError(
            "Box or FUEL changes detected. Review frames.json before considering promotion."
        )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=Path, default=Path("data"))
    p.add_argument("--base", type=Path, default=BASE)
    p.add_argument("--model", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--v4", type=Path)
    p.add_argument(
        "--extra",
        action="append",
        default=[],
        choices=["mounted-south-v4", "mounted-blind-v4", "mounted-fuel-v4"],
    )
    a = p.parse_args()
    compare(a.base, a.model, a.root, a.output, a.v4, a.extra)
