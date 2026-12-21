"""Build checked caches for the V6 robot-only update and close-view development set."""

import json
from pathlib import Path

import cv2
import numpy as np

from scripts.joint_data import digest, local, reviewed
from scripts.robot_features import augment_mount, cache, extractor, perturbed
from scripts.robot_sources import AUDIT_SHA256, CALIBRATION
from scripts.train_mounted import BASE

ROOT = Path("data")
CACHE = ROOT / "v6-cache"


def examples(folder):
    seen = set()
    for row in json.loads((folder / "index.json").read_text()):
        path = local(folder, row["file"])
        if digest(path) != row["sha256"] or row["sha256"] in seen:
            raise ValueError("Changed or repeated image")
        seen.add(row["sha256"])
        for line in row["rows"]:
            label, x, y, w, h = map(float, line.split())
            if label != 1 or not (
                0 < w <= 1
                and 0 < h <= 1
                and w / 2 - 1e-6 <= x <= 1 - w / 2 + 1e-6
                and h / 2 - 1e-6 <= y <= 1 - h / 2 + 1e-6
            ):
                raise ValueError("Invalid robot label")
        yield path, row["rows"], row["group"]


def larger(frame, truth, seed):
    yield perturbed(frame, truth, np.random.default_rng(seed), large=True)


def dev():
    source = ROOT / CALIBRATION
    if digest(source / "approved.json") != AUDIT_SHA256[CALIBRATION]:
        raise ValueError("Changed calibration set")
    return [(p, lab, row["group"]) for p, lab, _, row in reviewed(source)]


def tagged(subset):
    return [(p, lab, subset) for p, lab, _ in examples(ROOT / "close-v6" / subset)]


def prepare():
    cv2.setNumThreads(1)
    run = extractor(BASE)
    for name, rows, variants, dense in (
        ("close", list(examples(ROOT / "close-v6/labels")), augment_mount, False),
        ("drive", tagged("drive"), augment_mount, False),
        ("silver", tagged("silver"), None, True),
        ("calibration", dev(), None, True),
        ("zoom", dev(), larger, True),
    ):
        cache(ROOT, run, rows, name, variants, dense, location=CACHE)


if __name__ == "__main__":
    prepare()
