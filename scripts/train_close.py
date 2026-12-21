"""Fit and export V6 using a single shared backbone and fixed box and FUEL channels."""

import json
from dataclasses import asdict
from pathlib import Path

import cv2
import numpy as np

from scripts.close_data import CACHE, ROOT
from scripts.joint_data import digest
from scripts.robot_export import apply_head, combine, validate
from scripts.robot_features import widths
from scripts.robot_fit import TRAIN, Recipe, data, fit_level, predict, prior_weights
from scripts.train_balanced import OFFSETS, summarize
from scripts.train_mounted import BASE, PARENT, parent

MODELS = Path("models/joint-bench")
OLD = MODELS / "balanced-v5"
MODEL = MODELS / "close-v6-final"
V5 = "440bf66f6c6a0ed2c8b12a66227d95bd157559882ce9b3a8fcdfdee9bf29f9db"
V5_CACHE = ROOT / "v5-release-cache"
MANIFESTS = {
    "drive": "2b50febf4c55f3d4d38b79c8f2ca94418b76a26954fc6372c18d4ba266d566cc",
    "labels": "516d361bd48d11675c526eec6deb5ae72d9fb1000910db1dbdf5949c8aa7b8c9",
    "silver": "f3d801fce00c7182838561cef36693575d5722dfa094c15e742a94ffd3608b65",
}
NEW_CACHE = {
    "close": "b6a91f208366088a6d9d4b41a640b520437ec0006488cc3ea8b783120be3020e",
    "drive": "ed436f390a8620319e0e51d6e002c728b129b995cc4bf954e9b4ed7a93cacda3",
    "patches": "10e4d111f19d26d8364bc6049b64e2be74abad7badb2bd95f6ed6269bc9e704b",
    "calibration": "1086b0c1c9bb30a0739ca17c48f5ce05656682d7ab65161ecbaf7d2c5372ec1e",
    "silver": "f7dbbfb195a657d7d50b3b5fa71d8042ff09a0bbee3b83bac0cb0179952fb5d9",
    "zoom": "ce529ffdb2696346e9e35c66a781e5565f411b3aa1abbdd54df84b1249d50a8e",
}
RECIPE = Recipe(
    seed=6019,
    updates=680,
    width=48,
    prior=0.22,
    power=0.02,
    positive=1.04,
    quality_start=0.38,
    relative_mix=0.15,
)
FIT = ("close", "drive", "patches")
# Only strides 16 and 32 receive new learned weights. Stride 8 keeps
# its original classifier and receives a bounded confidence adjustment.
MIX = (0, 0.38, 0.25)
BIAS = (-0.06, 0, 0)


def checked_inputs():
    if (
        digest(OLD / "last.onnx") != V5
        or digest(OLD / "update.npz")
        != "9f8cdd8573475e7360317baa92dd66ccd7d924efdb6227f2981ac80ca4987d45"
        or digest(OLD / "training.json")
        != "f663fbaa8ec8c787dd237ce5d966f4ea78cb0b64b333cd3db2a628c70bef506a"
    ):
        raise ValueError("Expected the original standard V5 release")
    prior = json.loads((OLD / "training.json").read_text())
    for name in TRAIN + ("jackson",):
        if digest(V5_CACHE / name / "index.json") != prior["cache"][name]["sha256"]:
            raise ValueError(f"V5 cache changed in {name}")
    for name, sha in MANIFESTS.items():
        if digest(ROOT / "close-v6" / name / "index.json") != sha:
            raise ValueError(f"Image or label manifest changed for {name}")
    for name, sha in NEW_CACHE.items():
        if digest(CACHE / name / "index.json") != sha:
            raise ValueError(f"Unexpected cache in {name}")
    return prior["training_views"] + sum(
        len(json.loads((CACHE / n / "index.json").read_text())) for n in FIT
    )


def ramp(weights, i, vec, bias, strength):
    """Fold a soft unit ramp into two hidden channels. No image-dependent branching."""
    prefix = f"p{i}_"

    def append(k, v, axis=0):
        weights[prefix + k] = np.concatenate(
            [weights[prefix + k], np.asarray(v, np.float32)], axis=axis
        )

    append("w", [vec * 10, vec * 10])
    append("b", [bias * 10, (bias - 1) * 10])
    append("v", [[strength / 10, -strength / 10]], 1)


def calibrate(weights, graph, *, wide_gain=0.6, support_gains=((0, 0.26), (2, 0.60))):
    """Use width, height and a prior logit directly from the frozen affine projections."""
    from onnx import numpy_helper

    params = {p.name: p for p in graph.graph.initializer}
    if not np.array_equal(weights["taps"], np.arange(5)):
        raise ValueError("Expected five feature taps")
    # A low bumper can have weak general robot evidence. Give a bounded
    # boost to boxes wider than twice their height on the medium grid.
    boxes = numpy_helper.to_array(params["model.23.cv2.1.2.weight"])[:, :, 0, 0]
    bias = numpy_helper.to_array(params["model.23.cv2.1.2.bias"])
    contrast = np.array([1, -2, 1, -2], np.float32)
    shape = np.zeros(sum(widths(1)), np.float32)
    shape[-32:-16] = contrast @ boxes
    ramp(weights, 1, shape * 0.6, (contrast @ bias) * 0.6, wide_gain)
    # On the other grids require supporting evidence from the original V2
    # robot projection. Unconditional shifts hurt precision in the first fit.
    prior = prior_weights(graph)
    for i, gain in support_gains:
        v, c = prior[i]
        support = np.zeros(sum(widths(i)), np.float32)
        support[-96:-32] = v
        ramp(weights, i, support / 4, (c + 5) / 4, gain)
    validate(weights)
    return weights


def learn():
    # Keep group insertion order deterministic, including the background pool.
    groups = data(V5_CACHE, TRAIN, train=True)
    groups.update(data(CACHE, FIT, train=True))
    original = dict(np.load(OLD / "update.npz", allow_pickle=False))
    learned = {**original, "prior": np.full(3, RECIPE.prior, np.float32)}
    for i in (1, 2):
        learned.update(fit_level(groups, i, RECIPE))
        learned[f"p{i}_c"] += OFFSETS[i]
    return original, learned


def export(target, weights, stats, *, version="V6"):
    import onnx

    graph = apply_head(parent(BASE), weights)
    onnx.checker.check_model(graph)
    target.mkdir(exist_ok=False, parents=True)
    path = target / "last.onnx"
    onnx.save(graph, path)
    np.savez(target / "update.npz", **weights)
    receipt = target / "training.json"
    receipt.write_text(json.dumps(stats, indent=2, allow_nan=False) + "\n")
    meta = json.loads(BASE.with_suffix(".json").read_text())
    meta.update(
        model_path=str(path.resolve()),
        parent_onnx_sha256=PARENT,
        onnx_sha256=digest(path),
        weights_sha256=digest(target / "update.npz"),
        training_sha256=digest(receipt),
        weights_format="robot_residual_v5_npz",
        fuel_guard_threshold=0.25,
        note=f"Private {version} evaluation export. Shares one backbone for robot and FUEL.",
    )
    path.with_suffix(".json").write_text(json.dumps(meta, indent=2) + "\n")
    print(target, digest(path), stats["development"])


def main():
    import torch

    torch.set_num_threads(3)
    cv2.setNumThreads(1)
    views = checked_inputs()
    original, learned = learn()
    dev = {
        "original": data(CACHE, ["calibration"], train=False)
        + data(V5_CACHE, ["jackson"], train=False),
        "crops": data(CACHE, ["zoom"], train=False),
        "practice": data(CACHE, ["silver"], train=False),
    }
    coef = prior_weights(parent(BASE))
    weights = calibrate(
        combine([original, learned], [1 - np.asarray(MIX), MIX], BIAS), parent(BASE)
    )
    stats = {
        "v5": V5,
        "profile": "close-v6-final",
        "development_includes": "V5 historical replay used to tune calibration",
        "training_views": views,
        "private_manifests": MANIFESTS,
        "cache": NEW_CACHE,
        "recipe": asdict(RECIPE),
        "mix": MIX,
        "bias": BIAS,
        "development": {
            n: summarize(predict(weights, frames, coefficients=coef))
            for n, frames in dev.items()
        },
    }
    export(MODEL, weights, stats)


if __name__ == "__main__":
    main()
