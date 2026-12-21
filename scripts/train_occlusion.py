"""V8 robot-only fitting on additional views, edge occlusion and motion blur."""

import json
from dataclasses import asdict

import cv2
import numpy as np

from scripts.close_data import ROOT, examples
from scripts.drive_data import supplemental
from scripts.joint_data import digest
from scripts.robot_export import combine
from scripts.robot_features import cache, extractor, perturbed
from scripts.robot_fit import TRAIN, Recipe, data, fit
from scripts.train_balanced import OFFSETS
from scripts.train_close import export
from scripts.train_drive import (
    CACHE,
    FEATURES,
    FIT,
    MODELS,
    PRIOR_CACHE,
    SOURCES,
    V5_CACHE,
    checked_views,
)
from scripts.train_drive import DEST as V7
from scripts.train_mounted import BASE

HERE = ROOT / "occlusion-v8"
OUTPUT = MODELS / "occlusion-v8"
REVIEW = "6ce8ac0551def768e12db84245acbbeef4e2949ad24b133b466435c12efe7f1c"
PREVIOUS = "a27f1cf7ff0040d517512943e5b28a95df61d020c00821bfb6ca372488f6a0cc"
FIT8 = Recipe(
    seed=8186,
    width=64,
    updates=1140,
    drop=0.29,
    prior=0.245,
    power=0.03,
    replay=0.38,
    quality_start=0.355,
    relative_mix=0.19,
    positive=1.14,
    density_power=0.33,
)


def occlude(frame, boxes, edge, cut):
    """Obscure one side with a foreground rail. Relabel all visible extents."""
    h, w = frame.shape[:2]
    lo, hi = np.array([0, 0]), np.array([w, h])
    axis = edge % 2
    if edge < 2:
        lo[axis] = cut
    else:
        hi[axis] = cut
    if not (0 < cut < (w, h)[axis]):
        raise ValueError("Cut must cross frame")
    # Apply a dark strip to the foreground without copying other targets.
    image = frame.copy()
    blocked = np.ones((h, w), bool)
    blocked[lo[1] : hi[1], lo[0] : hi[0]] = False
    image[blocked] = [29, 30, 32]
    if axis == 0:
        image[:, cut - 1 : cut + 1] = 84
    else:
        image[cut - 1 : cut + 1] = 84
    visible = []
    for a, b, r, t in boxes:
        x, y = max(a, lo[0]), max(b, lo[1])
        u, v = min(r, hi[0]), min(t, hi[1])
        if u - x >= 3 and v - y >= 3:
            visible.append([x, y, u, v])
    return image, visible


def variants(frame, truth, seed):
    rng = np.random.default_rng(seed)
    yield frame, truth
    for j in range(7):
        im, boxes = perturbed(
            frame, truth, rng, mirror=j % 2 == 0, large=bool(truth) and j in (2, 3, 5)
        )
        if j in (1, 2, 3, 6) and boxes:
            a = max(boxes, key=lambda q: (q[2] - q[0]) * (q[3] - q[1]))
            edge = int(rng.choice([0, 2, 0, 2, 1, 3]))
            cut = round(
                a[edge] + (a[(edge + 2) % 4] - a[edge]) * rng.uniform(0.16, 0.49)
            )
            if 0 < cut < im.shape[1 - (edge % 2)]:
                im, boxes = occlude(im, boxes, edge, cut)
        if j in (0, 2, 4, 5, 6):
            # Length in model pixels. Source cameras have different resolutions.
            k = 2 * round((1 + j % 4) * max(im.shape[:2]) / 512) + 1
            im = cv2.blur(im, (k, 1) if j != 5 else (1, k))
        yield im, boxes


def sources():
    if digest(HERE / "index.json") != REVIEW:
        raise ValueError("Changed V8 review")
    for p, lab, g in examples(HERE):
        yield p, lab, "v8-" + g
    for p, lab, _ in list(supplemental()) + list(examples(SOURCES / "fit")):
        yield p, lab, "v8-augmented-mount"
    for p, lab, g in examples(ROOT / "close-v6/drive"):
        yield p, lab, "v8-close"


def learn():
    import torch

    torch.set_num_threads(3)
    train = data(V5_CACHE, TRAIN, train=True)
    for root, keys in [
        (PRIOR_CACHE, FIT),
        (CACHE, tuple(FEATURES)),
        (HERE, ("features",)),
    ]:
        new = data(root, keys, train=True)
        if train.keys() & new.keys():
            raise ValueError("Repeated source")
        train.update(new)
    return combine([fit(train, FIT8)], [1.0], OFFSETS)


def train():
    checked_views()
    if digest(V7 / "last.onnx") != PREVIOUS:
        raise ValueError("V7 changed")
    cv2.setNumThreads(1)
    index = cache(
        ROOT, extractor(BASE), list(sources()), "features", variants, location=HERE
    )
    print("Learning", digest(index), flush=True)
    weights = learn()
    np.savez(HERE / "learned.npz", **weights)
    print("Head ready", digest(HERE / "learned.npz"))


FEATURE_HASH = "66746b97d4e84384a3ec2bcbf04118c4e2592e0120ea78848bed964b17a9efdd"


def release():
    if (
        digest(V7 / "last.onnx") != PREVIOUS
        or digest(V7 / "update.npz")
        != "d5df59c2faa4df725316ef34589e251a86cc3d3b368d21ac4fb440aa6d6e15fb"
    ):
        raise ValueError("V7 weights changed")
    index = HERE / "features/index.json"
    if digest(index) != FEATURE_HASH or digest(HERE / "index.json") != REVIEW:
        raise ValueError("V8 features changed")
    heads = [
        dict(np.load(p, allow_pickle=False))
        for p in (V7 / "update.npz", HERE / "learned.npz")
    ]
    weights = combine(heads, [[1 - x for x in MIX], MIX], BIAS)
    stats = {
        "profile": OUTPUT.name,
        "v7": PREVIOUS,
        "recipe": asdict(FIT8),
        "training_views": checked_views() + len(json.loads(index.read_text())),
        "fit_sha256": REVIEW,
        "feature_hash": FEATURE_HASH,
        "learned_sha256": digest(HERE / "learned.npz"),
        "mix": MIX,
        "bias": BIAS,
        "development": "Historical onboard except Q67, WPI 360, practice and synthetic blur. No continuous replay tuning.",
    }
    export(OUTPUT, weights, stats, version="V8")


# Fraction of new logits at strides 8/16/32. Preserve the largest-object head.
MIX = [0.125, 0.15, 0]
BIAS = [-0.02, 0, -0.04]

if __name__ == "__main__":
    if OUTPUT.exists():
        raise FileExistsError(OUTPUT)
    train()
    release()
