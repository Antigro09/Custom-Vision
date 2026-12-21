#!/usr/bin/env python3
"""Recheck the private pilot against its manifest and report training box diversity."""

import argparse
import hashlib
import json
from collections import Counter
from pathlib import Path

import cv2

if __package__:
    from .prepare_robot_pilot import SPLITS, fingerprint
else:
    from prepare_robot_pilot import SPLITS, fingerprint


def audit(base):
    rows = json.loads((base / "manifest.json").read_text())
    sizes, shapes = Counter(), Counter()
    seen, events, close = set(), {}, Counter()
    for split in SPLITS:
        ids = {r["id"] for r in rows if r["split"] == split}
        for folder, suffix in (("images", ".jpg"), ("labels", ".txt")):
            paths = {p.name for p in (base / folder / split).iterdir()}
            if paths != {i + suffix for i in ids}:
                raise ValueError(f"unexpected {folder} in {split}")
    hashes = []
    for r in rows:
        split, stem = r["split"], r["id"]
        if events.setdefault(r["event"], split) != split:
            raise ValueError("common event in different sets")
        image = base / "images" / split / (stem + ".jpg")
        digest = hashlib.sha256(image.read_bytes()).hexdigest()
        if digest != r["sha256"] or digest in seen:
            raise ValueError("changed or duplicate image")
        seen.add(digest)
        im = cv2.imread(str(image))
        fp = fingerprint(im)
        if fp != int(r["phash"], 16) or im.shape[:2] != (r["h"], r["w"]):
            raise ValueError("image mismatch")
        for prev, other in hashes:
            n = (prev ^ fp).bit_count()
            if n <= 3:
                raise ValueError("near-duplicate image")
            if n <= 7:
                if split != other["split"]:
                    close["between_sets"] += 1
                if (r["source"] == "notes") != (other["source"] == "notes"):
                    close["between_archives"] += 1
        hashes.append((fp, r))
        lines = (base / "labels" / split / (stem + ".txt")).read_text().splitlines()
        if not lines or len(lines) != r["count"]:
            raise ValueError("box count changed")
        for line in lines:
            cls, x, y, w, h = map(float, line.split())
            if cls != 0 or not (
                0 < w <= 1
                and 0 < h <= 1
                and w / 2 - 1e-7 <= x <= 1 - w / 2 + 1e-7
                and h / 2 - 1e-7 <= y <= 1 - h / 2 + 1e-7
            ):
                raise ValueError("invalid remapped box")
            if split == "train":
                ratio = w * r["w"] / (h * r["h"])
                shapes[
                    "wide"
                    if ratio >= 1.35
                    else "tall"
                    if ratio <= 1 / 1.35
                    else "middle"
                ] += 1
                sizes[
                    "small" if w * h < 0.01 else "large" if w * h >= 0.15 else "middle"
                ] += 1
    stems = {
        source: {
            Path(r["file"])
            .stem.split(".rf.")[0]
            .removeprefix("rf_" if source == "rf_frc" else "")
            for r in rows
            if r["source"] == source
        }
        for source in ("rf_frc", "notes")
    }
    return {
        "related_stems": len(stems["notes"] & stems["rf_frc"]),
        "images": len(seen),
        "train_area": dict(sizes),
        "train_aspect": dict(shapes),
        "similar_pairs_4_to_7_bits": dict(close),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path)
    print(json.dumps(audit(parser.parse_args().dataset), indent=2))
