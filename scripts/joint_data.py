"""Prepare private FUEL + robot fine-tuning data. Use train_joint.py for partial labels."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import random
import shutil
from collections import Counter
from pathlib import Path

import cv2
import numpy as np
import yaml

if __package__:
    from .prepare_robot_pilot import TEST, VALIDATION, fingerprint
else:
    from prepare_robot_pilot import TEST, VALIDATION, fingerprint

COVERAGE = {"both": (1, 1), "robotonly": (0, 1), "fuelonly": (1, 0)}
NAMES = ["fuel", "robot"]


def coverage(image):
    """Per-image supervision for (FUEL, robot). An unrecognized source is an error."""
    key = Path(image).name.split("--", 1)[0]
    if key not in COVERAGE:
        raise ValueError(f"Missing label coverage for {image}")
    return COVERAGE[key]


def labels(path, robot=False, known=(1, 1)):
    result = []
    for line in path.read_text().splitlines():
        if not line.strip():
            continue
        name, *values = line.split()
        x, y, w, h = map(float, values)
        if name not in (("0",) if robot else ("0", "1")):
            raise ValueError(f"Bad class in {path}")
        cls = 1 if robot else int(name)
        if (
            not known[cls]
            or not all(math.isfinite(v) for v in (x, y, w, h))
            or min(w, h) <= 0
            or min(x - w / 2, y - h / 2) < -1e-5
            or max(x + w / 2, y + h / 2) > 1.00001
        ):
            raise ValueError(f"Bad box or coverage in {path}: {line}")
        result.append(f"{cls} {' '.join(values)}")
    if len(set(result)) != len(result):
        raise ValueError(f"Duplicate label in {path}")
    return result


def local(root, relative):
    p = (root / relative).resolve()
    if not p.is_relative_to(root.resolve()) or not p.is_file():
        raise ValueError(f"Missing or unsafe member {relative}")
    return p


def reviewed(folder):
    for row in json.loads((folder / "approved.json").read_text()):
        if (
            row["split"] not in ("train", "test")
            or not row["group"]
            or not row["source"]
        ):
            raise ValueError("Every reviewed item needs split, group and source")
        im, lab = local(folder, row["image"]), local(folder, row["label"])
        known = "robotonly" if row.get("unknown_fuel", False) else "both"
        boxes = labels(lab, known=COVERAGE[known])
        if folder.name == "empty-v2" and (boxes or known != "both"):
            raise ValueError(im)
        if folder.name == "tall-v2" and not any(b.startswith("1 ") for b in boxes):
            raise ValueError(im)
        yield im, boxes, known, row


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def samples(fuel):
    """Cutouts from training originals, excluding edge-truncated and ambiguous cases."""
    result = []
    for name in (fuel / "train.txt").read_text().splitlines():
        if not Path(name).stem.isdigit():
            continue
        path = local(fuel, name)
        rows = labels(fuel / "labels/train" / (path.stem + ".txt"))
        if len(rows) != 1:
            continue
        frame = cv2.imread(str(path))
        h, w = frame.shape[:2]
        _, x, y, a, b = map(float, rows[0].split())
        l, t, r, d = map(
            round, ((x - a / 2) * w, (y - b / 2) * h, (x + a / 2) * w, (y + b / 2) * h)
        )
        if min(l, t, w - r, h - d) >= 4 and 0.9 < (r - l) / (d - t) < 1.1:
            result.append(frame[t:d, l:r].copy())
    if not result:
        raise ValueError("No complete training cutouts")
    return result


def paste(frame, boxes, tiles, rng):
    """Place small FUEL over training-only distractors, never cover another label."""
    out = list(boxes)
    h, w = frame.shape[:2]
    size = max(h, w)
    occupied = []
    for row in boxes:
        _, x, y, a, b = map(float, row.split())
        occupied.append(
            ((x - a / 2) * w, (y - b / 2) * h, (x + a / 2) * w, (y + b / 2) * h)
        )
    for _ in range(rng.randint(2, 9)):
        r = max(4, round(rng.uniform(0.009, 0.034) * size))
        if 4 * r >= min(w, h):
            continue
        for _ in range(50):
            x, y = rng.randrange(r + 1, w - r), rng.randrange(max(h // 4, r + 1), h - r)
            if not any(
                x + r > left and y + r > top and x - r < right and y - r < bottom
                for left, top, right, bottom in occupied
            ):
                tile = cv2.resize(
                    rng.choice(tiles), (2 * r, 2 * r), interpolation=cv2.INTER_AREA
                )
                mask = np.zeros((2 * r, 2 * r), np.uint8)
                cv2.circle(mask, (r, r), r - 1, 255, -1)
                cv2.copyTo(tile, mask, frame[y - r : y + r, x - r : x + r])
                occupied.append((x - r, y - r, x + r, y + r))
                out.append(f"0 {x / w:.7f} {y / h:.7f} {2 * r / w:.7f} {2 * r / h:.7f}")
                break
    return out


def prepare(root, out, expanded=False):
    cv2.setNumThreads(1)
    out.mkdir(exist_ok=False, parents=True)
    for name in ("images", "labels"):
        for split in ("train", "val", "test"):
            (out / name / split).mkdir(parents=True)
    index, seen, groups = [], set(), {}
    old = root / "robots-public-v1"
    pilot = json.loads((old / "manifest.json").read_text())
    # Keep the original robot event tests and validation events out of fine tuning.
    held = [int(r["phash"], 16) for r in pilot if r["split"] != "train"]
    trainprints = []

    def add(image, boxes, scope, split, source, group, origin, expected=None):
        sha = digest(image)
        if sha in seen or (expected and expected != sha):
            raise ValueError(f"Duplicate or changed image {image}")
        if groups.setdefault(group, split) != split:
            raise ValueError(f"Group overlaps splits {group}")
        if split == "train" and group in TEST | VALIDATION:
            raise ValueError(group)
        frame = cv2.imread(str(image))
        if frame is None:
            raise ValueError(image)
        fp = fingerprint(frame)
        if any(
            (fp ^ other).bit_count() <= 7
            for other in (held if split == "train" else trainprints)
        ):
            raise ValueError(f"Possible cross-split duplicate: {image}")
        (trainprints if split == "train" else held).append(fp)
        stem = f"{scope}--{sha[:24]}"
        dest = out / "images" / split / (stem + image.suffix.lower())
        shutil.copyfile(image, dest)
        target = out / "labels" / split / (stem + ".txt")
        target.write_text("".join(b + "\n" for b in boxes))
        seen.add(sha)
        index.append(
            {
                "image": dest.relative_to(out).as_posix(),
                "sha256": sha,
                "label_sha256": digest(target),
                "group": group,
                "source": source,
                "origin": str(origin),
                "split": split,
                "coverage": scope,
                "fuel": sum(b.startswith("0 ") for b in boxes),
                "robot": sum(b.startswith("1 ") for b in boxes),
                "phash": f"{fp:016x}",
            }
        )

    fuel = root / "augmented-fuel"
    for split in ("val", "train"):
        for name in (fuel / f"{split}.txt").read_text().splitlines():
            image = local(fuel, name)
            box = labels(fuel / "labels" / split / (image.stem + ".txt"))
            add(
                image,
                box,
                "both",
                split,
                "synthetic" if "synthetic" in name else "project516",
                f"fuel-{split}",
                name,
            )
    rng = random.Random(1086)
    # Stratified replay from the robot checkpoint's training set.
    budget = [
        ("notes", 55),
        ("rf_frc", 40),
        ("hz", 55),
        ("mv", 55),
        ("mine_corner", 45),
        ("bumper_offpal", 20),
    ]
    if expanded:
        budget = [
            ("notes", 120),
            ("rf_frc", 80),
            ("hz", 265),
            ("mv", 250),
            ("mine_corner", 205),
            ("bumper_offpal", 80),
        ]
        cutouts = samples(fuel)
        paste_rng = random.Random(2086)
        (out / "work").mkdir()
    for source, n in budget:
        for r in rng.sample(
            [r for r in pilot if r["split"] == "train" and r["source"] == source], n
        ):
            img = old / "images" / "train" / (r["id"] + ".jpg")
            box = labels(old / "labels" / "train" / (r["id"] + ".txt"), robot=True)
            scope = (
                "both"
                if source == "notes" or r["event"].startswith("2025")
                else "robotonly"
            )
            add(img, box, scope, "train", source, r["event"], r["file"], r["sha256"])
            if expanded and source == "notes":
                frame = cv2.imread(str(img))
                merged = paste(frame, box, cutouts, paste_rng)
                if len(merged) > len(box):
                    path = out / "work" / img.name
                    if not cv2.imwrite(str(path), frame):
                        raise OSError(path)
                    add(
                        path,
                        merged,
                        "both",
                        "train",
                        "synthetic-mixed",
                        r["event"],
                        r["id"],
                    )
                    path.unlink()
    if expanded:
        parents = {row["id"]: row for row in pilot if row["split"] == "train"}
        for image, box, scope, row in reviewed(root / "mixed-train-v2"):
            parent = parents.get(row["parent_id"])
            if (
                parent is None
                or parent["sha256"] != row["parent_sha256"]
                or parent["event"] != row["event"]
                or scope != "both"
                or row["split"] != "train"
                or {b[0] for b in box} != {"0", "1"}
            ):
                raise ValueError(f"Unknown mixed source or coverage: {image}")
            add(
                image,
                box,
                scope,
                "train",
                "mixed-train-v2",
                row["event"],
                row["image"],
                row["sha256"],
            )
    negatives = root / "robot-negatives-v1"
    for name in (negatives / "train.txt").read_text().splitlines():
        if Path(name).name.startswith("neg-notes-"):
            image = local(negatives, name)
            if labels(negatives / "labels" / (image.stem + ".txt")):
                raise ValueError(image)
            add(image, [], "both", "train", "notes-empty", "notes", name)
    for name in ("empty-v2", "tall-v2"):
        for image, box, scope, row in reviewed(root / name):
            add(
                image,
                box,
                scope,
                row["split"],
                name,
                row["group"],
                row["image"],
                row.get("sha256"),
            )
    (out / "manifest.json").write_text(json.dumps(index, indent=2) + "\n")
    (out / "joint.yaml").write_text(
        yaml.safe_dump(
            {
                "path": str(out.resolve()),
                "train": "images/train",
                "val": "images/val",
                "names": NAMES,
            }
        )
    )
    for split in ("train", "val", "test"):
        rows = [r for r in index if r["split"] == split]
        print(
            split,
            len(rows),
            {k: sum(r[k] for r in rows) for k in NAMES},
            Counter(r["source"] for r in rows),
            Counter(r["coverage"] for r in rows),
        )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=Path, default=Path("data"))
    p.add_argument("--out", type=Path, required=True)
    p.add_argument(
        "--expanded",
        action="store_true",
        help="Full broadcast training replay and mixed scenes",
    )
    a = p.parse_args()
    prepare(a.root, a.out, a.expanded)
