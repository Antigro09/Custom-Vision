"""V5 training and comparison splits. Never infer the role of an image from detections."""

from __future__ import annotations

import json
from collections import Counter

import cv2

from scripts.joint_data import digest, labels, local, reviewed
from scripts.prepare_robot_pilot import TEST, VALIDATION, fingerprint
from scripts.train_mounted import HELD, TRAIN, partition

V4_HELD = ("mounted-south-v4", "mounted-blind-v4", "mounted-fuel-v4")
FRESH = ("mounted-mil92-v5", "mounted-hh9-v5", "mounted-gal-v5")
# Collected after freezing V5. These matches never enter a fit.
AUDIT = ("audit-hh20-v5", "audit-sm7-v5")
CALIBRATION = "calibrate-robot-v5"
CONFIRM = "confirm-robot-v5"
CONFIRM_DRIVES = ("confirm-hh4", "confirm-galq", "confirm-u31", "confirm-w76")
EXPANSION = "extra-train-v5"
REPLICATION = "extra-hold-v5"
EXPANSION_DRIVES = ("g33", "g71", "g82", "g17", "f2", "sf7", "b48")
REPLICA_DRIVES = ("u25", "w1", "g44", "g106", "b11")
REPLICAS = tuple("replica-" + k for k in REPLICA_DRIVES)
AUDIT_SHA256 = {
    AUDIT[0]: "c207c7ad6c7d66501bdf613bcb312f20d24ee188e99b618106d8d912fa41799d",
    AUDIT[1]: "cf1d0b64cfcc76cfc1c980df0b43f7e0a621f8c94b8e485aa8b57cc00c4396e5",
    CALIBRATION: "57347019fb966afb008fd9a9de0caaf6c46f7b4f48ba157b8a1cc80cc5a5fe6f",
    CONFIRM: "1627b49d3cf2a2e7ce97f4151609e682f226cbfc89ad9b3bfd2a891ebef69473",
    EXPANSION: "b5aafbf0e64038854f1a85bd6372e52e70932845d4c5a21fa24c155248dbd953",
    REPLICATION: "be6929fca0635cd97b97f500851432b2afdeedefd0fb7355dc7ed1cc8df8f4db",
}
TRAINING = {
    "new-mount": "mounted-fit-v5",
    "sideline": "field-fit-v5",
    "rgb": "mounted-rgb-v5",
}
FUEL = "fuel-regression-v5"
EXTRA = "replay-v5"
MIXED = ("practice-mixed-v5", "bare-base-v5")


def manifest_hashes(root):
    approved = (
        TRAIN
        + HELD
        + V4_HELD
        + FRESH
        + tuple(TRAINING.values())
        + ("mounted-v2", "mounted-extra-v2", "mixed-v2", FUEL, EXTRA)
    )
    paths = [name + "/approved.json" for name in approved]
    paths.extend(
        [
            "robots-public-v1/manifest.json",
            "joint-v2/manifest.json",
            FUEL + "/robot-review.json",
        ]
    )
    return {p: digest(root / p) for p in paths}


def vehicle_splits(
    root, *, audit=False, calibration=False, confirm=False, replicate=False
):
    """Check source frames as well as the rendered, sometimes cropped training images."""
    confirm = confirm or replicate
    held = FRESH
    training = tuple(TRAINING.values())
    if audit or calibration or confirm:
        held += AUDIT
    if calibration or confirm:
        held += (CALIBRATION,)
    if confirm:
        held += (CONFIRM,)
    if replicate:
        # Include the rejected/alternative training drives in the overlap check.
        # They never become part of the original V5 fit or a test panel.
        training += (EXPANSION,)
        held += (REPLICATION,)
    for folder in training + held:
        if (
            folder in AUDIT_SHA256
            and digest(root / folder / "approved.json") != AUDIT_SHA256[folder]
        ):
            raise ValueError(f"Supplemental manifest changed: {folder}")
    splits = partition(root, V4_HELD + held, additional_train=training)
    prior = set()
    for folder in (
        TRAIN + HELD + V4_HELD + ("mounted-v2", "mounted-extra-v2", "mixed-v2")
    ):
        for rec in json.loads((root / folder / "approved.json").read_text()):
            if rec.get("source_sha256"):
                prior.add(rec["source_sha256"])
    drives = {}
    for folder in training + held:
        expected = "test" if folder in held else "train"
        for p, rows, _, r in reviewed(root / folder):
            source = r["source_sha256"]
            role = "calibration" if folder == CALIBRATION else expected
            if (
                len(source) != 64
                or source in prior
                or r["split"] != expected
                or drives.setdefault(r["drive"], role) != role
                or (folder == CONFIRM and "confirm-" + r["drive"] not in CONFIRM_DRIVES)
                or (
                    folder == EXPANSION
                    and (
                        r["drive"] not in EXPANSION_DRIVES
                        or r["group"] != "team190-2025-train"
                    )
                )
                or (folder == REPLICATION and r["drive"] not in REPLICA_DRIVES)
                or (folder in AUDIT_SHA256 and p.stem.split("-")[0] != r["drive"])
                or r["robot"] != len(rows)
                or any(not line.startswith("1 ") for line in rows)
            ):
                raise ValueError(f"Bad source or crossed drive: {p}")
            prior.add(source)
    return splits


def fuel_examples(root):
    """The supplemental FUEL corpus cannot measure robot precision or false alarms."""
    folder = root / FUEL
    seen = set()
    total = 0
    for row in json.loads((folder / "approved.json").read_text()):
        path, lab = local(folder, row["image"]), local(folder, row["label"])
        rows = labels(lab, known=(1, 0))
        if (
            row["split"] != "test"
            or row["coverage"] != "fuelonly"
            or digest(path) != row["sha256"]
            or digest(lab) != row["label_sha256"]
            or row["sha256"] in seen
            or row["fuel"] != len(rows)
        ):
            raise ValueError(f"Invalid FUEL evaluation example: {path}")
        seen.add(row["sha256"])
        total += len(rows)
        yield path, rows
    if len(seen) != 1053 or total != 5901:
        raise ValueError("Incomplete supplemental FUEL replay")


def practice_examples(root):
    """Join a reviewed robot subset by content hash. Every image appears exactly once."""
    folder = root / FUEL
    overlay = {}
    coverage = Counter()
    for r in json.loads((folder / "robot-review.json").read_text()):
        lab = local(folder, r["label"])
        robot_rows = labels(lab, known=(0, 1))
        if (
            r["group"] not in MIXED
            or r["split"] != "test"
            or r["sha256"] in overlay
            or len(robot_rows) != r["robot"]
            or digest(lab) != r["label_sha256"]
        ):
            raise ValueError(f"Invalid practice review: {lab}")
        overlay[r["sha256"]] = (r["group"], r["image"], robot_rows)
        coverage[r["group"]] += 1
    if coverage != Counter(dict(zip(MIXED, (39, 46), strict=True))):
        raise ValueError("Incomplete practice review")
    for p, rows in fuel_examples(root):
        approved = overlay.pop(digest(p), None)
        if approved is None:
            yield FUEL, p, rows, ["fuel"]
        else:
            group, image, robot_rows = approved
            if local(folder, image) != p:
                raise ValueError("Mismatched practice image")
            yield group, p, rows + robot_rows, ["fuel", "robot"]
    if overlay:
        raise ValueError("Unmatched practice labels")


def extra_examples(root):
    """Keep only pre-reviewed members of the older public training archives."""
    seen = set()
    for p, rows, scope, r in reviewed(root / EXTRA):
        if (
            scope != "robotonly"
            or r["split"] != "train"
            or r["event"] in TEST | VALIDATION
            or r["group"] != "extra-replay"
            or not r["file"].startswith("train/images/")
            or digest(p) != r["sha256"]
            or digest(root / EXTRA / r["label"]) != r["label_sha256"]
            or r["sha256"] in seen
            or not rows
        ):
            raise ValueError(f"Invalid supplemental robot example: {p}")
        seen.add(r["sha256"])
        yield p, rows, r["group"]


def verify_inputs(
    root, *, audit=False, calibration=False, confirm=False, replicate=False
):
    """Reject duplicates and their mirrors before constructing a training cache."""
    splits = vehicle_splits(
        root, audit=audit, calibration=calibration, confirm=confirm, replicate=replicate
    )
    prior = set()
    for folder in ("robots-public-v1", "joint-v2"):
        for row in json.loads((root / folder / "manifest.json").read_text()):
            prior.add(int(row["phash"], 16))
    for folder in ("mounted-v2", "mounted-extra-v2", "mixed-v2"):
        for p, _, _, _ in reviewed(root / folder):
            prior.add(fingerprint(cv2.imread(str(p))))
    for p in (root / "robots-external-v1/images").glob("*.jpg"):
        prior.add(fingerprint(cv2.imread(str(p))))
    supplementary = {CALIBRATION: [], CONFIRM: [], EXPANSION: [], REPLICATION: []}
    for part in splits.values():
        for p, _, _ in part:
            if p.parent.parent.name in supplementary:
                supplementary[p.parent.parent.name].append(p)
            else:
                prior.add(fingerprint(cv2.imread(str(p))))

    def check(current, margin):
        seen = set()
        for p in current:
            im = cv2.imread(str(p))
            fp = fingerprint(im)
            flip = fingerprint(cv2.flip(im, 1))
            if any((h ^ v).bit_count() <= 7 for h in prior for v in (fp, flip)) or any(
                (h ^ v).bit_count() <= margin for h in seen for v in (fp, flip)
            ):
                raise ValueError(f"Repeated or mirrored example: {p}")
            seen.add(fp)
        prior.update(seen)
        return len(seen)

    check((p for _, p, _, _ in practice_examples(root)), 3)
    check((p for p, rows, g in extra_examples(root)), 5)
    for panel in supplementary.values():
        if panel:
            check(panel, 3)
    return splits


if __name__ == "__main__":
    from pathlib import Path

    cv2.setNumThreads(1)
    for key, records in verify_inputs(Path("data")).items():
        print(key, len(records), Counter(g for _, _, g in records))
