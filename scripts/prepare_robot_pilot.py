#!/usr/bin/env python3
"""Build the private robot-only research pilot from two pinned public archives.

See docs/ROBOT-PILOT.md for attribution, rights, filtering limits and split details.
Only read verified archive members. Never unzip paths or execute upstream YAML.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import re
import zipfile
from collections import Counter
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

PARALLAX = "4647dc54101646184b6b00f5e3b397010c89a81aace7552f74f443b3d96ad84d"
NOTES = "8ef107408a819f1daa07fb98eb11daf2523bebbb2c4fe464f9c07631a47f9eca"
VALIDATION = {"2026utwv", "2026hiho"}
TEST = {"2026casnd", "2026txama"}
BUDGET = {
    "hz": 420,
    "mv": 250,
    "mine_corner": 205,
    "bumper_offpal": 80,
    "rf_frc": 278,
    "notes": 1080,
}
SPLITS = ("train", "val", "test")


def checked(path, digest):
    with path.open("rb") as f:
        archive_hash = hashlib.sha256()
        for chunk in iter(lambda: f.read(1048576), b""):
            archive_hash.update(chunk)
        if archive_hash.hexdigest() != digest:
            raise ValueError(f"unexpected archive checksum for {path}")
    return zipfile.ZipFile(path)


def iou(a, b):
    x = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    y = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))

    def area(box):
        return (box[2] - box[0]) * (box[3] - box[1])

    return x * y / (area(a) + area(b) - x * y)


def robot_boxes(text):
    """Class 1 in both *specific* corpora. Discard duplicate annotations."""
    out = []
    for line in text.splitlines():
        if not line.strip():
            continue
        cls, x, y, w, h = map(float, line.split())
        if cls != 1:
            continue
        if not all(math.isfinite(v) for v in (x, y, w, h)) or min(w, h) <= 0:
            raise ValueError("invalid box")
        corners = (x - w / 2, y - h / 2, x + w / 2, y + h / 2)
        if min(corners) < -0.01 or max(corners) > 1.01:
            raise ValueError("box outside image")
        box = tuple(min(1.0, max(0.0, v)) for v in corners)
        if box[2] <= box[0] or box[3] <= box[1]:
            raise ValueError("empty box")
        if not any(iou(box, other) > 0.90 for other in out):
            out.append(box)
    return out


@dataclass
class Item:
    source: str
    event: str
    match: str
    label: str
    boxes: list

    @property
    def split(self):
        return (
            "val"
            if self.event in VALIDATION
            else "test"
            if self.event in TEST
            else "train"
        )


def inputs(parallax, notes, stats):
    candidates = {}
    for archive in (parallax, notes):
        for k in sorted(archive.namelist()):
            if not k.startswith("train/labels/") or not k.endswith(".txt"):
                continue
            name = Path(k).stem
            if archive is notes:
                source, event, match = "notes", "notes", "notes"
            else:
                source = next((s for s in BUDGET if name.startswith(s + "_")), None)
                if not source:
                    continue
                if source == "rf_frc":
                    event, match = source, source
                else:
                    m = re.search(r"_(20\d\d[a-z0-9]+)_([a-z]+\d+(?:m\d+)?)_", name)
                    if not m:
                        stats["unknown_match"] += 1
                        continue
                    event, match = m.group(1), m.group(0)
            try:
                raw = archive.read(k).decode()
                boxes = robot_boxes(raw)
            except ValueError:
                stats["malformed"] += 1
                continue
            if not boxes:
                stats["no_robot"] += 1
                continue
            # Note-only scenes may contain unlabelled robots. Avoid most prebuilt
            # mosaics by choosing the sparsest variant per original filename.
            if source == "notes" and len(raw.strip().splitlines()) > 2:
                stats["possible_mosaic"] += 1
                continue
            if len(boxes) > 6 and source != "rf_frc":
                stats["too_many_for_one_match"] += 1
                continue
            key = source, name.split(".rf.")[0]
            item = Item(source, event, match, k, boxes)
            if key in candidates:
                stats["variant"] += 1
                if len(candidates[key].boxes) <= len(boxes):
                    continue
            candidates[key] = item
    # Select evaluation events first. Stable ranks avoid split drift from ZIP ordering.
    return sorted(
        candidates.values(),
        key=lambda i: (
            i.split == "train",
            hashlib.sha256(("1086" + i.label).encode()).digest(),
        ),
    )


def fingerprint(image):
    thumb = cv2.resize(image, (32, 32), interpolation=cv2.INTER_AREA)
    dct = cv2.dct(cv2.cvtColor(thumb, cv2.COLOR_BGR2GRAY).astype(np.float32))[:8, :8]
    return int.from_bytes(np.packbits(dct > np.median(dct)).tobytes(), "big")


def prepare(items, parallax, notes, out, stats):
    out.mkdir(exist_ok=False, parents=True)
    for sub in ("images", "labels"):
        for split in SPLITS:
            (out / sub / split).mkdir(parents=True)
    by_match, by_event, by_source = Counter(), Counter(), Counter()
    seen, fps, records = set(), [], []
    for i in items:
        split = i.split
        if split == "train" and by_source[split, i.source] >= BUDGET[i.source]:
            stats["sampling"] += 1
            continue
        if i.source not in {"notes", "rf_frc"} and (
            by_match[i.match, i.source] >= (12 if split == "train" else 35)
            or by_event[i.event, i.source] >= (205 if i.source == "mine_corner" else 95)
        ):
            stats["sampling"] += 1
            continue
        source = notes if i.source == "notes" else parallax
        jpg = i.label.replace("/labels/", "/images/").replace(".txt", ".jpg")
        if jpg not in source.NameToInfo:
            stats["no_jpg"] += 1
            continue
        raw = source.read(jpg)
        digest = hashlib.sha256(raw).hexdigest()
        im = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
        if im is None or min(im.shape[:2]) < 64:
            stats["decode"] += 1
            continue
        fp = fingerprint(im)
        if digest in seen or any((fp ^ other).bit_count() <= 3 for other in fps):
            stats["duplicate"] += 1
            continue
        seen.add(digest)
        fps.append(fp)
        stem = i.source + "-" + digest[:20]
        (out / "images" / split / (stem + ".jpg")).write_bytes(raw)
        lines = []
        for a, b, c, d in i.boxes:
            lines.append(
                f"0 {(a + c) / 2:.8f} {(b + d) / 2:.8f} {c - a:.8f} {d - b:.8f}\n"
            )
        (out / "labels" / split / (stem + ".txt")).write_text("".join(lines))
        by_match[i.match, i.source] += 1
        by_event[i.event, i.source] += 1
        by_source[split, i.source] += 1
        records.append(
            {
                "id": stem,
                "split": split,
                "source": i.source,
                "file": jpg,
                "sha256": digest,
                "phash": f"{fp:016x}",
                "event": i.event,
                "match": i.match,
                "count": len(i.boxes),
                "w": im.shape[1],
                "h": im.shape[0],
            }
        )
    summary = {}
    for split in SPLITS:
        rows = [r for r in records if r["split"] == split]
        if not rows:
            raise ValueError(f"missing {split} images")
        summary[split] = {
            "images": len(rows),
            "boxes": sum(r["count"] for r in rows),
            "events": Counter(r["event"] for r in rows),
            "sources": Counter(r["source"] for r in rows),
        }
    (out / "manifest.json").write_text(json.dumps(records, indent=2) + "\n")
    summary["excluded"] = stats
    (out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    (out / "robot.yaml").write_text(
        "path: " + json.dumps(str(out.resolve())) + "\n"
        "train: images/train\nval: images/val\ntest: images/test\nnames:\n  0: robot\n"
    )
    print(json.dumps(summary, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--parallax", type=Path, required=True)
    parser.add_argument("--notes", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    stats = Counter()
    with checked(args.parallax, PARALLAX) as p, checked(args.notes, NOTES) as n:
        prepare(inputs(p, n, stats), p, n, args.output, stats)


if __name__ == "__main__":
    main()
