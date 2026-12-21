"""Matched private V2 through V5 replay with a frame-level FUEL regression check."""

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
from scripts.robot_sources import (
    AUDIT,
    AUDIT_SHA256,
    CALIBRATION,
    CONFIRM,
    EXPANSION,
    FRESH,
    FUEL,
    REPLICATION,
    V4_HELD,
    manifest_hashes,
    practice_examples,
    vehicle_splits,
    verify_inputs,
)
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


def validate_v5(base, model, root):
    """Replay exactly the trained update and verify the private input receipts."""
    from scripts.robot_export import apply_head

    meta = json.loads(model.with_suffix(".json").read_text())
    update = model.with_name("update.npz")
    receipt = model.with_name("training.json")
    if (
        meta["parent_onnx_sha256"] != PARENT
        or meta["weights_format"] != "robot_residual_v5_npz"
        or meta["fuel_guard_threshold"] != 0.25
        or digest(update) != meta["weights_sha256"]
        or digest(receipt) != meta["training_sha256"]
        or digest(model) != meta["onnx_sha256"]
    ):
        raise ValueError("V5 lineage mismatch")
    train = json.loads(receipt.read_text())
    if train["inputs"] != manifest_hashes(root):
        raise ValueError("Input manifests changed since fit")
    if "motion" in train and (
        train["motion"]["manifest"] != AUDIT_SHA256[EXPANSION]
        or digest(root / EXPANSION / "approved.json") != AUDIT_SHA256[EXPANSION]
    ):
        raise ValueError("Motion receipt changed")
    if "calibration" in train:
        expected = train["calibration"]["manifest"]
        if expected != AUDIT_SHA256[CALIBRATION] or expected != digest(
            root / CALIBRATION / "approved.json"
        ):
            raise ValueError("Calibration receipt changed")
    with np.load(update, allow_pickle=False) as weights:
        graph = apply_head(parent(base), dict(weights))
    if graph.SerializeToString() != model.read_bytes():
        raise ValueError("Unexpected changes outside the V5 robot classifier")


def dataset(
    root, out, extra, *, expanded=False, audit=False, confirm=False, replicate=False
):
    if audit:
        splits = verify_inputs(root, audit=True, confirm=confirm, replicate=replicate)
    else:
        splits = vehicle_splits(root) if expanded else partition(root, extra)
    yield from cases(root, root / "joint-v2", out, ["mounted-extra-v2", "mixed-v2"])
    for path, rows, _ in splits["test"]:
        group = path.parent.parent.name
        if group == CALIBRATION:
            continue
        if group == CONFIRM:
            group = "confirm-" + path.stem.split("-")[0]
        if group == REPLICATION:
            group = "replica-" + path.stem.split("-")[0]
        yield (
            group,
            path,
            boxes(rows, cv2.imread(str(path)).shape),
            NAMES,
        )

    if expanded:
        for group, path, rows, known in practice_examples(root):
            yield group, path, boxes(rows, cv2.imread(str(path)).shape), known


def same_fuel(record):
    # A changed robot score can still win class selection over a frozen FUEL score.
    def detections(key):
        return sorted(
            (d["bbox_xyxy"], d["confidence"])
            for d in record[key]
            if d["label"] == "fuel"
        )

    return all(
        detections("v2") == detections(n) for n in ("v3", "v4", "v5") if n in record
    )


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


def compare(
    base,
    model,
    root,
    out,
    v4=None,
    extra=(),
    v5=None,
    *,
    audit=False,
    confirm=False,
    replicate=False,
):
    confirm = confirm or replicate
    audit = audit or confirm
    if audit and not v5:
        raise ValueError("The supplemental audit needs a V5 comparison")
    if v5:
        if v4 is None or extra:
            raise ValueError("V5 requires --v4 and includes all extras automatically")
        if (
            digest(model)
            != "2596af88c930b4ae7eb759b5283215936b2e209ed6dd9505aca1cfaa8a6b512d"
            or digest(v4)
            != "889ca059396827acc912e24b1978be3561f756d24373d623083ecdc06e6bbe3b"
        ):
            raise ValueError("Expected the exact V3 and V4 baselines")
        validate_v5(base, v5, root)
        extra = V4_HELD + FRESH + (FUEL,) + (AUDIT if audit else ())
        if confirm:
            extra += (CONFIRM,)
        if replicate:
            extra += (EXPANSION, REPLICATION)
    frozen = {n: digest(root / n / "approved.json") for n in extra}
    validate_model(base, model, root)
    cv2.setNumThreads(1)
    models = {"v2": base, "v3": model}
    if v4:
        validate_model(base, v4, root)
        models["v4"] = v4
    if v5:
        models["v5"] = v5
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
    for index, (group, path, truth, known) in enumerate(
        dataset(
            root,
            out,
            extra,
            expanded=bool(v5),
            audit=audit,
            confirm=confirm,
            replicate=replicate,
        )
    ):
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
            if not np.isfinite(raw[name]).all():
                raise ValueError(f"Nonfinite inference for {path} in {name}")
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
    if v5:
        validate_v5(base, v5, root)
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
    if v5:
        train = json.loads(v5.with_name("training.json").read_text())
        if "calibration" in train:
            summary["robot_shift"] = train["calibration"]["shift"]
        if "motion" in train:
            summary["motion_stride"] = train["motion"]["stride"]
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
        "--v5", type=Path, help="Include all mounted and supplemental FUEL replays"
    )
    p.add_argument(
        "--extra",
        action="append",
        default=[],
        choices=["mounted-south-v4", "mounted-blind-v4", "mounted-fuel-v4"],
    )
    p.add_argument(
        "--audit",
        action="store_true",
        help="Also replay both later matches on the same exports",
    )
    p.add_argument(
        "--confirm",
        action="store_true",
        help="Include the audit and four final, separate drives",
    )
    p.add_argument(
        "--replicate",
        action="store_true",
        help="Include confirmation and the five later Team 190 replays",
    )
    a = p.parse_args()
    compare(
        a.base,
        a.model,
        a.root,
        a.output,
        a.v4,
        a.extra,
        a.v5,
        audit=a.audit,
        confirm=a.confirm,
        replicate=a.replicate,
    )
