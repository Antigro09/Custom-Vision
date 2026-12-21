"""Train V7 single-pass robot classifiers. Exclude evaluation clips from the fit."""

import json
from dataclasses import asdict

import cv2
import numpy as np

from scripts.close_data import CACHE as PRIOR_CACHE
from scripts.drive_data import CACHE, SOURCES
from scripts.joint_data import digest
from scripts.robot_export import combine
from scripts.robot_fit import TRAIN, Recipe, data, fit
from scripts.train_balanced import OFFSETS
from scripts.train_close import FIT, MODELS, OLD, V5, V5_CACHE, checked_inputs, export
from scripts.train_close import MODEL as V6_DIR

V6 = "bc8721bfeef6dc71dc787ac2e2cf5153ab03e92ccf0406294552c8cc7818c4b1"
DEST = MODELS / "drive-v7"
FEATURES = {
    "extra-drives": "3ab95347d41102b98ba5f343a842122c412ea9f881e413c2ac61b0ee7916c876",
    "new-drives": "6f43fd6ecfc2bb2a299a294639a65789983a34bf332318669d296eb3714c2e3b",
}
FIT_HASH = "b8e96193ea8bb428fe6bba05501ea1e01ee6440b32a48ccfea5838d8c360b0b1"
RECIPES = (
    Recipe(
        seed=7108,
        updates=920,
        width=56,
        drop=0.32,
        prior=0.24,
        power=0.024,
        replay=0.39,
        quality_start=0.36,
        relative_mix=0.20,
        positive=1.15,
        density_power=0.36,
    ),
    Recipe(
        seed=7919,
        updates=840,
        width=48,
        drop=0.29,
        prior=0.32,
        power=0.05,
        replay=0.46,
        quality_start=0.40,
        relative_mix=0.12,
        positive=1.05,
        density_power=0.24,
    ),
)


def checked_views():
    n = checked_inputs()
    if digest(SOURCES / "fit/index.json") != FIT_HASH:
        raise ValueError("Review changed")
    for k, sha in FEATURES.items():
        path = CACHE / k / "index.json"
        if digest(path) != sha:
            raise ValueError("New drive features changed")
        n += len(json.loads(path.read_text()))
    return n


def learn():
    import torch

    torch.set_num_threads(3)
    cv2.setNumThreads(1)
    train = data(V5_CACHE, TRAIN, train=True)
    for folder, keys in [(PRIOR_CACHE, FIT), (CACHE, tuple(FEATURES))]:
        additional = data(folder, keys, train=True)
        if train.keys() & additional.keys():
            raise ValueError("Duplicate training group")
        train.update(additional)
    for recipe in RECIPES:
        print("Fitting", recipe.seed, flush=True)
        yield combine([fit(train, recipe)], [1.0], OFFSETS)


# Frozen before evaluating continuous video and the reserved snapshots.
# Rows = V5, V6, recall fit, precision fit. Columns = strides 8, 16 and 32.
MIX = [[0.70, 0.50, 0], [0, 0, 1], [0.15, 0.50, 0], [0.15, 0, 0]]
BIAS = [0.05, 0.04, 0]
WIDE_GAIN = 1.0


def release(heads):
    from scripts.train_close import calibrate
    from scripts.train_mounted import BASE, parent

    if (
        digest(V6_DIR / "last.onnx") != V6
        or digest(V6_DIR / "update.npz")
        != "7dce26fc99e719f8edbf219403e18ef3732dd3a67a9c673c8e34f89369befafe"
    ):
        raise ValueError("Use original V6 weights")
    prior = [
        dict(np.load(folder / "update.npz", allow_pickle=False))
        for folder in (OLD, V6_DIR)
    ]
    weights = combine(prior + list(heads), MIX, BIAS)
    weights = calibrate(weights, parent(BASE), wide_gain=WIDE_GAIN, support_gains=())
    stats = {
        "profile": DEST.name,
        "v5": V5,
        "v6": V6,
        "training_views": checked_views(),
        "cache": FEATURES,
        "fit_sha256": FIT_HASH,
        "recipes": [asdict(r) for r in RECIPES],
        "mix": MIX,
        "bias": BIAS,
        "wide_gain": WIDE_GAIN,
        "development": "Historical onboard (excluding Q67), WPI 360, practice and broadcast. No temporal tuning.",
    }
    export(DEST, weights, stats, version="V7")


if __name__ == "__main__":
    checked_views()
    if DEST.exists():
        raise FileExistsError(DEST)
    release(learn())
