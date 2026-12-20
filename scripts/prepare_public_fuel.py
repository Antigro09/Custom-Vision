#!/usr/bin/env python3
"""Audit the public mono examples, keeping their absolute paths out of source control."""
import hashlib
import json
import sys
from pathlib import Path

import cv2
import yaml

from fetch_public_fuel import PUBLIC, DATA_REV, ROOT, matches

# Keep the hub sequence (32–43), close-up sequence (49–52) and wall group
# (26–28, 30–31) together. Same venue throughout, no independent deployment test.
VALIDATION = frozenset({26, 27, 28, 30, 31, 44, 45, 53, 54})
OUTPUT = ROOT / "data" / "public-fuel"


sys.path.insert(0, str(ROOT))
from custom_vision.fuel_data import labels


def prepare(source=PUBLIC, output=OUTPUT):
    manifest = json.loads((source / "source.json").read_text())
    if manifest["commit"] != DATA_REV:
        raise ValueError("Fetch the pinned revision first")
    records = {r["path"]: r for r in manifest["entries"]}
    rows, digests = [], set()
    for i in range(1, 55):
        if i == 3:
            continue
        image = source / f"{i}.png"
        label = image.with_suffix(".txt")
        if not all(matches(p, records[p.name]) for p in (image, label)):
            raise ValueError(f"Bad source pair {i}")
        boxes = labels(label.read_text())
        bgr = cv2.imread(str(image), cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
        if bgr is None or not boxes:
            raise ValueError(f"Invalid public sample {i}")
        digest = hashlib.sha256(bgr).hexdigest()
        if digest in digests:
            raise ValueError("Duplicate image")
        digests.add(digest)
        h,w = bgr.shape[:2]
        scale = min(960 / max(h,w), 1.)
        bgr = cv2.resize(bgr, (round(w*scale), round(h*scale)), interpolation=cv2.INTER_AREA)
        part = "val" if i in VALIDATION else "train"
        img = output / "images" / part / f"{i}.jpg"
        txt = output / "labels" / part / label.name
        for parent in (img.parent, txt.parent):
            parent.mkdir(parents=True, exist_ok=True)
        if not cv2.imwrite(str(img), bgr, [cv2.IMWRITE_JPEG_QUALITY, 96]):
            raise RuntimeError(f"Failed to save {img}")
        txt.write_text(label.read_text())
        rows.append(dict(id=i, split=part, boxes=len(boxes), source_sha256=records[image.name]["lfs"]["oid"]))
    for part in ("train", "val"):
        split = [r for r in rows if r["split"] == part]
        # Explicit image lists prevent a stale file in the directory joining a split.
        (output / f"{part}.txt").write_text("".join(f"./images/{part}/{r['id']}.jpg\n" for r in split))
        print(part, len(split), "images", sum(r["boxes"] for r in split), "boxes")
    (output / "fuel.yaml").write_text(yaml.safe_dump({
        "path":str(output.resolve()), "train":"train.txt", "val":"val.txt", "names":{0:"fuel"}}))
    (output / "audit.json").write_text(json.dumps(dict(source=manifest["url"], revision=DATA_REV,
        license=manifest["license"], excluded={"3.txt":"missing image"}, photos=rows), indent=2)+"\n")


if __name__ == "__main__":
    prepare()
