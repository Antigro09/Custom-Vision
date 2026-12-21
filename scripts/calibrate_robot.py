"""Fit the optional motion variant and/or calibrate V5 using development drives only."""

from __future__ import annotations

import argparse
import hashlib
import json
from collections import Counter
from dataclasses import asdict
from pathlib import Path

import cv2
import numpy as np

from scripts.compare_mounted import validate_v5
from scripts.joint_data import digest
from scripts.robot_export import apply_head, combine
from scripts.robot_features import (
    augment_blur,
    augment_mount,
    check_cache,
    check_index,
    extractor,
)
from scripts.robot_features import cache as cache_views
from scripts.robot_fit import (
    FIELD_DEV,
    MOUNT_DEV,
    TRAIN,
    Recipe,
    data,
    fit_level,
    predict,
    prior_weights,
)
from scripts.robot_sources import AUDIT_SHA256, CALIBRATION, EXPANSION, verify_inputs
from scripts.train_balanced import OFFSETS, grouped_fit, summarize, verify_export
from scripts.train_mounted import BASE, parent, unpack

LOCKED = "440bf66f6c6a0ed2c8b12a66227d95bd157559882ce9b3a8fcdfdee9bf29f9db"
SHIFTS = tuple(-k / 20 for k in range(11))
MOTION = Recipe(
    seed=12511, updates=720, prior=0.25, replay=0.42, drop=0.28, positive=1.08
)


def choose(trials):
    """Prefer recall subject to precision floors on both the pooled and added drives."""

    def meets(c, pct):
        return c["tp"] > 0 and 100 * c["tp"] >= pct * (c["tp"] + c["fp"])

    eligible = [r for r in trials if meets(r["combined"], 80) and meets(r["added"], 75)]
    if not eligible:
        raise ValueError("No tested setting reached both precision targets")
    best = max(eligible, key=lambda r: (r["combined"]["tp"], r["shift"]))
    return best["shift"]


def additional(run, test):
    # All new cameras were reserved as whole drives in the private manifest.
    # The separate confirmation matches never enter this function.
    for p, rows, group in test:
        if p.parent.parent.name == CALIBRATION:
            frame, truth = unpack(p, rows)
            raw, planes, t = run(frame)
            yield group, planes, raw[0], t, truth


def split_motion(splits):
    """Keep extra train images out of the parent cache and all calibration folds."""
    original = [r for r in splits["fit"] if r[0].parent.parent.name != EXPANSION]
    extra = [r for r in splits["fit"] if r[0].parent.parent.name == EXPANSION]
    if len(extra) != 137 or {r[2] for r in extra} != {"team190-2025-train"}:
        raise ValueError("Missing or ungrouped motion training set")
    return {**splits, "fit": original}, extra


def motion_training(root, base, location, groups, original, extra):
    run = extractor(base)
    onboard = [r for r in original if r[0].parent.parent.name != "field-fit-v5"]
    checks = {}
    for name, rows, variants, dense in (
        ("additional", extra, augment_mount, True),
        ("moving", onboard + extra, augment_blur, False),
    ):
        index = cache_views(root, run, rows, name, variants, dense, location=location)
        checks[name] = check_index(root, index, rows, name, variants, dense)
    extended = groups.copy()
    for g, values in data(location, tuple(checks), train=True).items():
        # The held camera must exclude all views, including its new matches.
        if g not in groups:
            raise ValueError("Unexpected camera in motion training")
        extended[g] = [
            tuple(np.concatenate((a, b)) for a, b in zip(old, new, strict=True))
            for old, new in zip(groups[g], values, strict=True)
        ]

    def refine(weights, held):
        new = {**weights, **fit_level(extended, 1, MOTION, exclude=(held,))}
        new["prior"] = weights["prior"].copy()
        new["prior"][1] = MOTION.prior
        new["p1_c"] = new["p1_c"] + np.float32(OFFSETS[1])
        return new

    return refine, {
        "stride": 16,
        "recipe": asdict(MOTION),
        "cache": checks,
        "manifest": AUDIT_SHA256[EXPANSION],
    }


def calibrate(root, cache, base, src, out, *, motion_cache=None):
    import onnx
    import torch

    if out.exists():
        raise FileExistsError(out)
    if digest(src) != LOCKED:
        raise ValueError("Expected the original, uncalibrated V5")
    validate_v5(base, src, root)
    cv2.setNumThreads(1)
    torch.set_num_threads(2)
    train = json.loads(src.with_name("training.json").read_text())
    splits = verify_inputs(root, calibration=True, replicate=motion_cache is not None)
    if motion_cache is not None:
        splits, extra_train = split_motion(splits)
    if check_cache(root, cache, splits) != train["cache"]:
        raise ValueError("V5 cache changed")
    coeff = prior_weights(parent(base))
    oof = []
    groups = data(cache, TRAIN, train=True)
    refine = None
    if motion_cache is not None:
        refine, train["motion"] = motion_training(
            root, base, motion_cache, groups, splits["fit"], extra_train
        )
        train["parent_development"] = train.pop("development")
        train["parent_export"] = train.pop("export")
        train["parent_training_views"] = train.pop("training_views")
        train["training_views_by_stride"] = [train["parent_training_views"]] * 3
        train["training_views_by_stride"][1] += sum(
            c["views"] for c in train["motion"]["cache"].values()
        )
    weights, dev = grouped_fit(
        groups,
        data(cache, MOUNT_DEV, train=False),
        coeff,
        collect=oof,
        refine=refine,
    )
    if (
        motion_cache is None
        and apply_head(parent(base), weights).SerializeToString() != src.read_bytes()
    ):
        raise ValueError("V5 refit changed")
    if motion_cache is not None:
        train["development"] = dev
    extra = predict(
        weights, additional(extractor(base), splits["test"]), coefficients=coeff
    )
    if len(extra) != 93 or len(oof) != 177 or len({row[0] for row in extra}) != 4:
        raise ValueError("Incomplete calibration split")
    trials = []
    for shift in SHIFTS:
        original = summarize(oof, shift)
        added = summarize(extra, shift)
        combined = dict(Counter(original) + Counter(added))
        trials.append(
            {"shift": shift, "oof": original, "added": added, "combined": combined}
        )
    shift = choose(trials)
    print("Selected global robot shift", shift, flush=True)
    updated = combine([weights], [1], (shift,) * 3)
    graph = apply_head(parent(base), updated)
    onnx.checker.check_model(graph)
    field = predict(updated, data(cache, FIELD_DEV, train=False), coefficients=coeff)
    check = verify_export(graph, root, cache, field)
    # Keep the original fit receipts separate from the optional calibration measurements.
    train["calibration"] = {
        "uncalibrated_sha256": hashlib.sha256(
            apply_head(parent(base), weights).SerializeToString()
        ).hexdigest(),
        "manifest": AUDIT_SHA256[CALIBRATION],
        "trials": trials,
        "shift": shift,
        "selection": "Most pooled matches at >=80% pooled precision and >=75% on the four added drives, then smallest bias magnitude",
        "export": check,
    }
    if digest(root / CALIBRATION / "approved.json") != AUDIT_SHA256[CALIBRATION]:
        raise ValueError("Calibration manifest changed during the run")
    if (
        motion_cache is not None
        and digest(root / EXPANSION / "approved.json") != AUDIT_SHA256[EXPANSION]
    ):
        raise ValueError("Motion manifest changed during the run")
    out.mkdir(parents=True)
    target = out / "last.onnx"
    onnx.save(graph, target)
    np.savez(out / "update.npz", **updated)
    (out / "training.json").write_text(
        json.dumps(train, indent=2, allow_nan=False) + "\n"
    )
    meta = json.loads(src.with_suffix(".json").read_text())
    meta.update(
        model_path=str(target.resolve()),
        robot_shift=shift,
        onnx_sha256=digest(target),
        weights_sha256=digest(out / "update.npz"),
        training_sha256=digest(out / "training.json"),
        note="Optional development-calibrated V5. Keep the same 0.25 cutoff.",
    )
    target.with_suffix(".json").write_text(json.dumps(meta, indent=2) + "\n")
    validate_v5(base, target, root)
    print(meta["onnx_sha256"], check)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=Path, default=Path("data"))
    p.add_argument("--cache", type=Path, default=Path("data/v5-release-cache"))
    p.add_argument("--base", type=Path, default=BASE)
    p.add_argument(
        "--src", type=Path, default=Path("models/joint-bench/balanced-v5/last.onnx")
    )
    p.add_argument("--out", type=Path, required=True)
    p.add_argument(
        "--motion-cache",
        type=Path,
        help="Also train the stride-16 motion variant in this separate cache",
    )
    args = p.parse_args()
    calibrate(
        args.root,
        args.cache,
        args.base,
        args.src,
        args.out,
        motion_cache=args.motion_cache,
    )
