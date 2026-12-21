"""Audit reviewed V6 sources, repeated frames and the source of each panoramic view."""

import argparse
import json
import re
from pathlib import Path

import cv2
import numpy as np

from scripts.close_data import ROOT, dev, examples
from scripts.compare_close import new_views, prior
from scripts.joint_data import digest, local
from scripts.prepare_robot_pilot import fingerprint
from scripts.robot_fit import TRAIN
from scripts.train_close import V5_CACHE


def perspective(image, yaw, pitch=-8, width=640, height=360, fov=105):
    """Rectilinear view of an equirectangular training archive. Angles in degrees."""
    lat, lon = np.deg2rad([pitch, yaw])
    y, x = np.mgrid[:height, :width]
    f = width * 0.5 / np.tan(np.deg2rad(fov / 2))
    x = (x - width * 0.5 + 0.5) / f
    y = (height * 0.5 - 0.5 - y) / f
    z = np.cos(lat) - y * np.sin(lat)
    t = np.sin(lat) + y * np.cos(lat)
    u = (np.arctan2(x, z) + lon) / (2 * np.pi) + 0.5
    v = 0.5 - np.arctan2(t, np.hypot(x, z)) / np.pi
    return cv2.remap(
        image,
        (u * image.shape[1] - 0.5).astype("f"),
        (v * image.shape[0] - 0.5).astype("f"),
        cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_WRAP,
    )


def views(raw):
    used = set()
    for path, row in new_views():
        m = re.fullmatch(r"(s[17])(b?)_(\d\d)([012])", path.stem)
        if not m:
            raise ValueError("Unknown panoramic key")
        match, rear, index, axis = m.groups()
        src = json.loads((raw / (match + ".json")).read_text())[int(index)]
        path_in = local(raw, src["path"])
        if (
            digest(path_in) != src["sha256"]
            or src["sha256"] in used
            or row["group"] != match + "-360"
            or not src["original_name"].startswith(
                f"SF{match[-1]}_-_WPI_-_190_360_POV_"
            )
        ):
            raise ValueError("Duplicate, changed or unexpected source")
        used.add(src["sha256"])
        yaw = ([-99, 99, 180] if rear else [-56, 0, 56])[int(axis)]
        image = perspective(cv2.imread(str(path_in)), yaw)
        # Reproduce the intermediate JPEG used during hand labeling.
        ok, buf = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 96])
        if not ok or not np.array_equal(cv2.imdecode(buf, 1), cv2.imread(str(path))):
            raise ValueError("Projection does not match the reviewed image")
    return len(used)


def screen(paths, prior_hashes, within=4):
    seen = set()
    for p in paths:
        im = cv2.imread(str(p))
        hashes = (fingerprint(im), fingerprint(cv2.flip(im, 1)))
        if any((a ^ b).bit_count() <= 7 for a in hashes for b in prior_hashes) or any(
            (a ^ b).bit_count() <= within for a in hashes for b in seen
        ):
            raise ValueError(f"Possible repeated or mirrored frame {p.name}")
        seen.add(hashes[0])
    prior_hashes.update(seen)
    return len(seen)


def verify(raw):
    cv2.setNumThreads(1)
    sources = {p for p, _ in prior()}
    sources.update(p for p, _, _ in dev())
    for part in (*TRAIN, "jackson"):
        index = json.loads((V5_CACHE / part / "index.json").read_text())
        sources.update(local(ROOT, r["image"]) for r in index if r["view"] == 0)
    prior_hashes = {fingerprint(cv2.imread(str(p))) for p in sources}
    counts = {}
    for name in ("labels", "drive", "silver", "panorama"):
        counts[name] = screen(
            (p for p, _, _ in examples(ROOT / "close-v6" / name)), prior_hashes
        )
    if views(raw) != counts["panorama"]:
        raise ValueError("Incomplete projection audit")
    print("Screened originals", len(sources), counts)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("raw", type=Path)
    verify(parser.parse_args().raw)
