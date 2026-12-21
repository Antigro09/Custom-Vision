"""Prepare V7 robot-only features. Keep evaluation frames out of every fit."""

import hashlib
import json

import cv2

from scripts.close_data import ROOT, examples
from scripts.joint_data import digest, local, reviewed
from scripts.robot_features import augment_mount, cache, extractor
from scripts.robot_sources import AUDIT_SHA256, EXPANSION, EXPANSION_DRIVES
from scripts.train_mounted import BASE

CACHE = ROOT / "v7-cache"
SOURCES = ROOT / "drives-v7"
FILM = ROOT / "mounted-v2/work/Team-6907-FRC 9483 Robot POV - 2024 Milstein Q67.mp4"
MOVIE_HASH = "ee432334261e1b160b0965b57a40f9873768d828ea3af3a281d26478fc5533cf"


def supplemental():
    folder = ROOT / EXPANSION
    if digest(folder / "approved.json") != AUDIT_SHA256[EXPANSION]:
        raise ValueError("Expansion split changed")
    for p, labels, _, r in reviewed(folder):
        if (
            r["split"] != "train"
            or r["drive"] not in EXPANSION_DRIVES
            or digest(p) != r["sha256"]
            or len(labels) != r["robot"]
            or any(not lab.startswith("1 ") for lab in labels)
        ):
            raise ValueError("Unreviewed expansion data")
        yield p, labels, "expansion-190"


def prepare():
    cv2.setNumThreads(1)
    run = extractor(BASE)
    cache(
        ROOT, run, list(supplemental()), "extra-drives", augment_mount, location=CACHE
    )
    cache(
        ROOT,
        run,
        list(examples(SOURCES / "fit")),
        "new-drives",
        augment_mount,
        location=CACHE,
    )


MOTION_HASH = "42efc00de42109c4390066f3624556a41100042f7c20fb22f8f70e7b1173234f"
CHALLENGE_HASH = "2a5ad3eeb31a4f497b71105be94e5fc5c417234686164ba6f3e7b3be5713863f"

CONFIRM_HASH = "757298a3e9d86fbf2590ad2f82f2e578467b6e96fda3a313ec61858cb92ac74b"


def motion(confirm=False):
    """Read source indices, never a guessed frame rate or a shuffled archive."""
    folder = SOURCES / ("confirm" if confirm else "motion")
    if digest(FILM) != MOVIE_HASH or digest(folder / "index.json") != (
        CONFIRM_HASH if confirm else MOTION_HASH
    ):
        raise ValueError("Changed match or frame labels")
    records = json.loads((folder / "index.json").read_text())
    if confirm:
        first = SOURCES / "motion/index.json"
        if digest(first) != MOTION_HASH or {r["index"] for r in records} & {
            r["index"] for r in json.loads(first.read_text())
        }:
            raise ValueError("Clip reuse or changed development frames")
    cap = cv2.VideoCapture(str(FILM))
    try:
        fps = cap.get(cv2.CAP_PROP_FPS)
        if abs(fps - 30000 / 1001) > 0.0001:
            raise ValueError("Unexpected capture rate")
        cursor = -1
        for entry in records:
            index = entry["index"]
            if index <= cursor:
                raise ValueError("Out of order")
            while cursor < index:
                if not cap.grab():
                    raise ValueError("Missing match frame")
                cursor += 1
            ok, im = cap.retrieve()
            if not ok or im.shape != (360, 640, 3):
                raise ValueError("Unexpected source shape")
            path = local(folder, entry["file"])
            # Duplicate the original Q67 score-strip crop and JPEG transport.
            ok, buf = cv2.imencode(".jpg", im[52:], [cv2.IMWRITE_JPEG_QUALITY, 97])
            if (
                not ok
                or digest(path) != entry["sha256"]
                or hashlib.sha256(buf).hexdigest() != entry["sha256"]
            ):
                raise ValueError("Match frame differs from review")
            yield path, entry, index / fps
    finally:
        cap.release()


def challenge():
    from scripts.compare_joint import boxes

    folder = SOURCES / "challenge"
    if digest(folder / "index.json") != CHALLENGE_HASH:
        raise ValueError("Changed challenge")
    for p, labels, g in examples(folder):
        im = cv2.imread(str(p))
        yield (
            p,
            {
                "group": "maryward" if "Maryward" in g else "champs-practice",
                "size": list(im.shape[1::-1]),
                "truth": boxes(labels, im.shape),
                "known": ["robot"],
                "sha256": digest(p),
            },
        )


if __name__ == "__main__":
    prepare()
