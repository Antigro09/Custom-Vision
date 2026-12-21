#!/usr/bin/env python3
"""Positive-only domain shift check using a local TeamParadox parallax-det-v5 validation ZIP."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
from zipfile import ZipFile

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts.benchmark_clusters import runtime
from scripts.evaluate_fuel import evaluate


def score(run, archive, size):
    """Class zero in this data is FUEL. Never extract or redistribute the images."""
    rows = []
    with ZipFile(archive) as z:
        for name in z.namelist():
            if not name.startswith(("val/labels/hz_", "val/labels/ch_corner_")) or not name.endswith(".txt"):
                continue
            xywh = [list(map(float, row[1:])) for line in z.read(name).decode().splitlines()
                    if (row := line.split()) and row[0] == "0"]
            if not xywh:
                continue
            path = name.replace("/labels/", "/images/")[:-4] + ".jpg"
            image = cv2.imdecode(np.frombuffer(z.read(path), np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                raise ValueError(f"Unreadable validation image {path}")
            h, w = image.shape[:2]
            truth = [[(x-a/2)*w, (y-b/2)*h, (x+a/2)*w, (y+b/2)*h] for x, y, a, b in xywh]
            side = [min(a*w, b*h)*min(size[0]/w, size[1]/h) for _, _, a, b in xywh]
            hits, extra, missed = evaluate(run(image), truth)
            rows.append(dict(id=Path(name).stem, hits=hits, unmatched=extra, missed=missed, apparent_px=side))
    if not rows:
        raise ValueError("No matching positive annotations in archive")
    sizes = [s for row in rows for s in row["apparent_px"]]
    return dict(frames=len(rows), labeled=len(sizes), hits=sum(row["hits"] for row in rows),
                median_short_side_px=float(np.median(sizes)), frames_by_id=rows)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--model", type=Path, required=True)
    cli.add_argument("--archive", type=Path, required=True)
    cli.add_argument("--report", type=Path)
    args = cli.parse_args()
    cv2.setNumThreads(1)
    info = json.loads(args.model.with_suffix(".json").read_text())
    run, _ = runtime(args.model, None, 720, False)
    size = info["input_size"]
    result = score(run, args.archive, [size, size] if isinstance(size, int) else size)
    with args.archive.open("rb") as stream:
        digest = hashlib.sha256()
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    result.update(archive_sha256=digest.hexdigest(), model_sha256=info["onnx_sha256"],
                  dataset="https://huggingface.co/datasets/TeamParadox/parallax-det-v5",
                  scope="Positive-only labeled matches. Other visible balls can be unlabeled.")
    print(json.dumps({k: v for k, v in result.items() if k != "frames_by_id"}, indent=2))
    if args.report:
        args.report.write_text(json.dumps(result, indent=2) + "\n")


if __name__ == "__main__":
    main()
