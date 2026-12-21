"""Build a local, offline comparison. Keep every referenced image under data/."""

import argparse
import json
import os
from pathlib import Path
from urllib.parse import quote

from scripts.compare_close import RESULT, ROOT
from scripts.compare_joint import assignments
from scripts.joint_data import digest
from scripts.mounted_report import replay_panels


def frame(r, folder, destination, version, cls):
    path = (folder / r["file"]).resolve()
    if not path.is_relative_to(ROOT.resolve()) or digest(path) != r["sha256"]:
        raise ValueError("Changed frame or path outside data")
    gt = [d["bbox_xyxy"] for d in r["truth"] if d["label"] == cls]
    panels = []
    found = []
    for k in ["v5", version]:
        hits = [d for d in r[k] if d["label"] == cls]
        predicted = list(assignments(gt, hits))
        matched = {i for _, i in predicted if i is not None}
        found.append(matched)
        panels.append(
            {
                "hits": [
                    [d["bbox_xyxy"], d["confidence"], i is not None]
                    for d, i in predicted
                ],
                "miss": [b for i, b in enumerate(gt) if i not in matched],
            }
        )
    return {
        "path": quote(os.path.relpath(path, destination)),
        "group": r["group"],
        "size": r["size"],
        "panels": panels,
        "gain": len(found[1] - found[0]),
        "loss": len(found[0] - found[1]),
        "large": any(
            (x2 - x1) * (y2 - y1) >= 0.15 * r["size"][0] * r["size"][1]
            for x1, y1, x2, y2 in gt
        ),
        "cls": cls,
    }


def load(folder):
    score = json.loads((folder / "scores.json").read_text())
    p = folder / "frames.json"
    if digest(p) != score["frames_sha256"]:
        raise ValueError("Changed predictions")
    return score, json.loads(p.read_text())


def render(version, folder=RESULT):
    score, rows = load(folder)
    other, views = load(ROOT / "joint-v6-360")
    if any(score["sha256"][k] != other["sha256"][k] for k in ("v5", version)):
        raise ValueError("Different comparison models")
    mounted = set(replay_panels({r["group"] for r in rows})["expanded"])
    frames = []
    for dataset, items in [(folder, rows), (ROOT / "joint-v6-360", views)]:
        for r in items:
            if r["group"] in mounted | {
                "bare-base-v5",
                "practice-mixed-v5",
                "s1-360",
                "s7-360",
            }:
                frames.append(frame(r, dataset, folder, version, "robot"))
            if r["group"] in (
                "fuel-regression-v5",
                "practice-mixed-v5",
                "bare-base-v5",
            ):
                frames.append(frame(r, dataset, folder, version, "fuel"))
    pairs = []
    for stat, cls in [
        (score["panels"]["expanded"], "robot"),
        (score["panels"]["bare-base-v5"], "robot"),
        (other["panels"]["panorama"], "robot"),
        (score["panels"]["color_practice"], "fuel"),
    ]:
        pairs.append([stat[cls]["models"][k] for k in ["v5", version]])
    payload = json.dumps(
        {"frames": frames, "pairs": pairs, "version": version},
        separators=(",", ":"),
        allow_nan=False,
    )
    html = (
        Path(__file__)
        .with_name("close_viewer.html")
        .read_text()
        .replace("__DATA__", payload.replace("<", r"\u003c"))
    )
    (folder / "index.html").write_text(html)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--version", choices=("v6",), default="v6")
    render(p.parse_args().version)
