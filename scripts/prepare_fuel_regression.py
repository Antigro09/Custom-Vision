"""Screen the validation portion of the public Boomermath FUEL archive for replay."""

import argparse
import hashlib
import json
import tarfile
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

from scripts.joint_data import digest, labels
from scripts.prepare_robot_pilot import fingerprint

ARCHIVE = "160ec54b84be50edca831f38a583b2a216363b22863fc4d69dc2a9ca8afd53ac"
SOURCE = "https://drive.google.com/file/d/1T-vliswXpQIomMncb-S1MTWgJmATIHmB/view"


def validation_files(archive):
    sha = hashlib.sha256()
    with archive.open("rb") as file:
        for chunk in iter(lambda: file.read(1024 * 1024), b""):
            sha.update(chunk)
    if sha.hexdigest() != ARCHIVE:
        raise ValueError("Expected the pinned FUEL dataset")
    items = {}
    with tarfile.open(archive, "r|gz") as tar:
        for m in tar:
            if not m.isfile() or "/valid/" not in m.name:
                continue
            path = Path(m.name)
            if path.suffix.lower() not in (".txt", ".jpg", ".jpeg", ".png"):
                continue
            kind = "label" if path.suffix.lower() == ".txt" else "image"
            record = items.setdefault(path.stem, {})
            # Empty label files represent frames without FUEL.
            minimum = 0 if kind == "label" else 1
            if kind in record or not minimum <= m.size < 20_000_000:
                raise ValueError(m.name)
            record[kind] = (m.name, tar.extractfile(m).read())
    if len(items) != 1085 or any(set(r) != {"image", "label"} for r in items.values()):
        raise ValueError("Missing validation pairs")
    return items


def screening(root, archive):
    items = validation_files(archive)
    prior = set()
    for key in ("joint-v2", "robots-public-v1"):
        prior.update(
            int(r["phash"], 16)
            for r in json.loads((root / key / "manifest.json").read_text())
        )
    for key in ("public-fuel", "augmented-fuel"):
        for p in (root / key / "images").glob("*/*"):
            im = cv2.imread(str(p))
            if im is not None:
                prior.add(fingerprint(im))
    for key in ("mounted-fit-v5", "mounted-fuel-v4", "mixed-v2"):
        for r in json.loads((root / key / "approved.json").read_text()):
            prior.add(fingerprint(cv2.imread(str(root / key / r["image"]))))
    dest = root / "fuel-regression-v5"
    (dest / "images").mkdir(parents=True, exist_ok=False)
    (dest / "labels").mkdir()
    approved = []
    stats = Counter()
    seen = set()
    for name, r in sorted(items.items()):
        member, encoded = r["image"]
        im = cv2.imdecode(np.frombuffer(encoded, np.uint8), 1)
        if im is None:
            raise ValueError(member)
        fp = fingerprint(im)
        mirror = fingerprint(cv2.flip(im, 1))

        def near(keys, margin, fp=fp, mirror=mirror):
            return any(
                min((h ^ fp).bit_count(), (h ^ mirror).bit_count()) <= margin
                for h in keys
            )

        if near(prior, 7):
            stats["near_prior"] += 1
            continue
        if near(seen, 3):
            stats["similar_validation"] += 1
            continue
        seen.add(fp)
        suffix = Path(member).suffix.lower()
        key = hashlib.sha256(name.encode()).hexdigest()[:16]
        path = dest / f"images/{key}{suffix}"
        lab = dest / f"labels/{key}.txt"
        path.write_bytes(encoded)
        lab.write_bytes(r["label"][1])
        count = len(labels(lab, known=(1, 0)))
        stats.update(frames=1, boxes=count)
        approved.append(
            {
                "image": str(path.relative_to(dest)),
                "label": str(lab.relative_to(dest)),
                "group": "boomermath-fuel",
                "source": SOURCE,
                "source_file": member,
                "sha256": digest(path),
                "label_sha256": digest(lab),
                "fuel": count,
                "phash": f"{fp:016x}",
                "split": "test",
                "coverage": "fuelonly",
            }
        )
    (dest / "approved.json").write_text(json.dumps(approved, indent=2) + "\n")
    (dest / "summary.json").write_text(
        json.dumps(dict(archive=ARCHIVE, **stats), indent=2) + "\n"
    )
    print(stats)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("--root", type=Path, default=Path("data"))
    args = parser.parse_args()
    screening(args.root, args.archive)
