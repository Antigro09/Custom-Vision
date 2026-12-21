"""Matched, offline 512px comparison of two separate raw heads vs one shared head.

Run with .venv-export/bin/python -m scripts.compare_joint. All scores and media stay local.
"""

import argparse
import json
import os
import time
from collections import defaultdict
from pathlib import Path

import cv2
import numpy as np

from custom_vision.objects import _RGBTensorPacker, decode_yolo_output, letterbox
from scripts.evaluate_fuel import iou
from scripts.evaluate_robot_pilot import read_examples
from scripts.joint_data import NAMES, digest, labels, reviewed
from scripts.prepare_robot_pilot import fingerprint

SIZE = 512


def load_engine(model, expected, *, raw=False):
    import onnxruntime as ort

    meta = json.loads(model.with_suffix(".json").read_text())
    if (
        meta["labels"] != expected
        or meta["onnx_sha256"] != digest(model)
        or meta["input_size"] != [SIZE, SIZE]
        or meta["output_format"] != "yolov8_raw"
        or meta["branch"] != "one_to_many_full"
    ):
        raise ValueError(f"Unexpected model or class order: {model}")
    options = ort.SessionOptions()
    options.intra_op_num_threads = 4
    options.inter_op_num_threads = 1
    options.add_session_config_entry("session.intra_op.allow_spinning", "0")
    engine = ort.InferenceSession(
        str(model), options, providers=["CPUExecutionProvider"]
    )
    if [o.shape for o in engine.get_outputs()] != [[1, 4 + len(expected), 5376]]:
        raise ValueError("Incomplete raw candidate grid")
    name = engine.get_inputs()[0].name

    def infer(batch, transform):
        result = engine.run(None, {name: batch})[0]
        if raw:
            return result
        return decode_yolo_output(result, expected, transform, 0.25, 0.45)

    return infer


def boxes(rows, shape):
    height, width = shape[:2]
    truth = []
    for row in rows:
        cls, x, y, w, h = map(float, row.split())
        truth.append(
            {
                "label": NAMES[int(cls)],
                "bbox_xyxy": [
                    (x - w / 2) * width,
                    (y - h / 2) * height,
                    (x + w / 2) * width,
                    (y + h / 2) * height,
                ],
            }
        )
    return truth


def stress(root, output):
    """New layout stress only. Reuses validation textures, never count as independent images."""
    rng = np.random.default_rng(1086)
    samples = []
    for path in sorted((root / "augmented-fuel/images/val").glob("*.jpg")):
        frame = cv2.imread(str(path))
        for target in boxes(
            labels(root / "augmented-fuel/labels/val" / (path.stem + ".txt")),
            frame.shape,
        ):
            x, y, r, b = map(round, target["bbox_xyxy"])
            if min(x, y, frame.shape[1] - r, frame.shape[0] - b) > 2:
                samples.append(frame[y:b, x:r])
    for i in range(24):
        # Two touching piles of 12 each, plus two isolated targets. Vary projected diameters.
        diam = ([14, 18, 22, 26] if i < 12 else [38, 46, 54, 62])[i % 4]
        frame = (
            np.clip(rng.normal(74, 11, (480, 800, 1)), 0, 255)
            .astype(np.uint8)
            .repeat(3, axis=2)
        )
        truth = []
        centers = [(90, 100), (710, 390)]
        for ox, oy in ((206, 310), (550, 145)):
            centers.extend(
                (
                    int(ox + (x - 1.5) * diam * 0.96 + (y % 2) * diam * 0.21),
                    int(oy + (y - 1) * diam * 0.93),
                )
                for x in range(4)
                for y in range(3)
            )
        for x, y in centers:
            a = x - diam // 2
            b = y - diam // 2
            tile = cv2.resize(
                samples[rng.integers(len(samples))],
                (diam, diam),
                interpolation=cv2.INTER_AREA,
            )
            mask = np.zeros((diam, diam), np.uint8)
            cv2.circle(mask, (diam // 2, diam // 2), diam // 2 - 1, 255, -1)
            cv2.copyTo(tile, mask, frame[b : b + diam, a : a + diam])
            truth.append({"label": "fuel", "bbox_xyxy": [a, b, a + diam, b + diam]})
        if i % 3 == 0:
            frame = cv2.blur(frame, (3, 1))
        path = output / f"stress-{i:02d}.jpg"
        if not cv2.imwrite(str(path), frame):
            raise OSError(path)
        yield "tiny-piles" if i < 12 else "medium-piles", path, truth, NAMES


def cases(root, prepared, output, extras):
    manifest = json.loads((prepared / "manifest.json").read_text())
    train = [int(r["phash"], 16) for r in manifest if r["split"] == "train"]
    for rec in manifest:
        if rec["split"] == "train":
            continue
        if rec["coverage"] != "both":
            raise ValueError(
                "Only fully annotated examples belong in the joint evaluation"
            )
        path = prepared / rec["image"]
        lab = prepared / "labels" / rec["split"] / (path.stem + ".txt")
        if digest(path) != rec["sha256"] or digest(lab) != rec["label_sha256"]:
            raise ValueError(path)
        yield (
            rec["source"],
            path,
            boxes(labels(lab), cv2.imread(str(path)).shape),
            NAMES,
        )
    groups = {r["group"] for r in manifest if r["split"] == "train"}
    sources = ["mounted-v2", *extras]
    if len(set(sources)) != len(sources):
        raise ValueError("Repeated comparison set")
    for name in sources:
        for path, rows, scope, rec in reviewed(root / name):
            if (
                rec["split"] != "test"
                or rec["group"] in groups
                or rec.get("event") in groups
                or scope != "both"
                or digest(path) != rec["sha256"]
            ):
                raise ValueError(path)
            frame = cv2.imread(str(path))
            fp = fingerprint(frame)
            if any((fp ^ t).bit_count() <= 7 for t in train):
                raise ValueError(f"overlap: {path}")
            yield name, path, boxes(rows, frame.shape), NAMES
    pilot = root / "robots-public-v1"
    old = json.loads((pilot / "manifest.json").read_text())
    for rec in old:
        if rec["split"] != "test":
            continue
        path = pilot / "images/test" / (rec["id"] + ".jpg")
        rows = labels(pilot / "labels/test" / (rec["id"] + ".txt"), robot=True)
        if digest(path) != rec["sha256"] or len(rows) != rec["count"]:
            raise ValueError(path)
        yield "broadcast", path, boxes(rows, (rec["h"], rec["w"])), ["robot"]
    for path, _, _, _ in read_examples(root / "robots-external-v1", old):
        rows = labels(
            root / "robots-external-v1/labels" / (path.stem + ".txt"), robot=True
        )
        frame = cv2.imread(str(path))
        fp = fingerprint(frame)
        if any((fp ^ t).bit_count() <= 7 for t in train):
            raise ValueError(f"overlap: {path}")
        yield "manual-2024", path, boxes(rows, frame.shape), NAMES
    yield from stress(root, output)


def assignments(truth, hits, minimum=0.5):
    """Each scored box with its one-to-one target index, or None for an extra."""
    free = set(range(len(truth)))
    for d in sorted(hits, key=lambda r: -r["confidence"]):
        best = max(
            sorted(free), key=lambda k: iou(truth[k], d["bbox_xyxy"]), default=None
        )
        if best is not None and iou(truth[best], d["bbox_xyxy"]) >= minimum:
            free.remove(best)
            yield d, best
        else:
            yield d, None


def unmatched(truth, hits, minimum=0.5):
    """Label indices still unmatched after confidence-ordered one-to-one matching."""
    return set(range(len(truth))).difference(
        k for _, k in assignments(truth, hits, minimum)
    )


def counts(truth, hits, shape):
    """Class-specific one-to-one matching, with tall and large-object slices."""
    free = unmatched(truth, hits)
    tp = len(truth) - len(free)
    stats = {
        "frames": 1,
        "tp": tp,
        "fp": len(hits) - tp,
        "fn": len(free),
        "negative": int(not truth),
        "alarm": int(not truth and bool(hits)),
    }
    for k, (x, y, r, b) in enumerate(truth):
        w, h = r - x, b - y
        for tag, condition in (
            ("tall", h >= 1.35 * w),
            ("large", w * h >= 0.15 * shape[0] * shape[1]),
        ):
            if condition:
                stats[tag] = stats.get(tag, 0) + 1
                stats[tag + "_tp"] = stats.get(tag + "_tp", 0) + int(k not in free)
    return stats


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=Path, default=Path("data"))
    p.add_argument("--prepared", type=Path, default=Path("data/joint-v1"))
    p.add_argument(
        "--fuel", type=Path, default=Path("models/joint-bench/fuel/best.onnx")
    )
    p.add_argument(
        "--robot", type=Path, default=Path("models/joint-bench/robot/last.onnx")
    )
    p.add_argument(
        "--joint", type=Path, default=Path("models/joint-bench/joint/last.onnx")
    )
    p.add_argument("--extra", action="append", default=[])
    p.add_argument("--output", type=Path, required=True)
    a = p.parse_args()
    cv2.setNumThreads(1)
    separate = [load_engine(a.fuel, ["fuel"]), load_engine(a.robot, ["robot"])]
    models = {"separate": separate, "joint": [load_engine(a.joint, NAMES)]}
    a.output.mkdir(exist_ok=False, parents=True)
    packer = _RGBTensorPacker((SIZE, SIZE), np.float32)
    timing = defaultdict(list)
    results = defaultdict(
        lambda: defaultdict(lambda: defaultdict(lambda: defaultdict(int)))
    )
    detail = []
    names = list(models)
    for idx, (group, path, truth, known) in enumerate(
        cases(a.root, a.prepared, a.output, a.extra)
    ):
        frame = cv2.imread(str(path))
        padded, transform = letterbox(frame, SIZE)
        batch = packer.pack(padded)
        if idx == 0:
            for _ in range(6):
                for engines in models.values():
                    for engine in engines:
                        engine(batch, transform)
        record = {
            "group": group,
            "file": os.path.relpath(path, a.output),
            "size": list(frame.shape[1::-1]),
            "truth": truth,
            "known": known,
        }
        for key in names:
            start = time.perf_counter()
            hits = models[key][0](batch, transform)
            if key == "separate":
                timing["fuel_first"].append(1000 * (time.perf_counter() - start))
                hits.extend(models[key][1](batch, transform))
            timing[key].append(1000 * (time.perf_counter() - start))
            record[key] = [
                {
                    "label": d["label"],
                    "confidence": d["confidence"],
                    "bbox_xyxy": d["bbox_xyxy"],
                }
                for d in hits
            ]
            for cls in known:
                stats = counts(
                    [d["bbox_xyxy"] for d in truth if d["label"] == cls],
                    [d for d in hits if d["label"] == cls],
                    frame.shape,
                )
                for field, val in stats.items():
                    results[group][cls][key][field] += val
        detail.append(record)
        names.reverse()
    summary = {
        "sha256": {n: digest(getattr(a, n)) for n in ["fuel", "robot", "joint"]},
        "frames": len(detail),
        "confidence": 0.25,
        "nms": 0.45,
        "iou": 0.5,
        "desktop_forward_decode_ms": {
            k: dict(
                zip(("p50", "p95"), np.percentile(v, [50, 95]).tolist(), strict=True)
            )
            for k, v in timing.items()
        },
        "groups": results,
    }
    (a.output / "scores.json").write_text(json.dumps(summary, indent=2) + "\n")
    (a.output / "frames.json").write_text(json.dumps(detail) + "\n")
    print(summary["desktop_forward_decode_ms"])
    for group, classes in results.items():
        for cls, items in classes.items():
            print(
                group,
                cls,
                *(
                    f"{model} {r['tp']} TP {r['fp']} FP {r['fn']} FN"
                    for model, r in items.items()
                ),
            )


if __name__ == "__main__":
    main()
