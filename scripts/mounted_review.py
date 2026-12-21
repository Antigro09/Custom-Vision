"""Build a private offline review of V2 through V5."""

import argparse
import json
import os
from bisect import bisect_right
from collections import Counter, defaultdict
from pathlib import Path
from urllib.parse import quote

from scripts.compare_joint import counts
from scripts.joint_data import digest

TEMPLATE = Path(__file__).with_suffix(".html")


def display_points(points):
    """Preserve all envelope corners and all 99 selectable thresholds in the player."""
    output = []
    ticks = [i / 100 for i in range(1, 100)]
    previous = 0
    for i, point in enumerate(points):
        next_cutoff = points[i + 1]["cutoff"] if i + 1 < len(points) else 0.0
        if point["matched"] > previous or bisect_right(
            ticks, point["cutoff"]
        ) != bisect_right(ticks, next_cutoff):
            output.append(point)
        previous = point["matched"]
    return output


def build(folder: Path) -> Path:
    folder = folder.resolve()
    rows = json.loads((folder / "frames.json").read_text())
    scores = json.loads((folder / "scores.json").read_text())
    if not rows or scores["frames"] != len(rows) or scores["iou"] != 0.5:
        raise ValueError("Expected matching, nonempty results scored at IoU 0.50")

    keys = ("v2", "v3", "v4", "v5")
    models = tuple(m for m in keys if m in rows[0])
    if len(models) < 2 or models != keys[: len(models)]:
        raise ValueError("Incomplete version sequence")
    totals = defaultdict(Counter)
    for row in rows:
        if tuple(m for m in keys if m in row) != models:
            raise ValueError("All frames must contain predictions for the same models")
        path = (folder / row["file"]).resolve()
        if not path.is_relative_to(folder.parent) or not path.is_file():
            raise ValueError("Images must stay within the private data folder")
        if path.suffix.lower() not in {".jpg", ".jpeg", ".png", ".webp"}:
            raise ValueError(f"Unsupported image format: {path.name}")
        if "sha256" in row and digest(path) != row["sha256"]:
            raise ValueError(f"Frame changed since evaluation: {path.name}")
        row["name"] = path.name
        row["file"] = quote(Path(os.path.relpath(path, folder)).as_posix())
        row["stats"] = {}
        for model in models:
            row["stats"][model] = {}
            for cls in row["known"]:
                truth = [x["bbox_xyxy"] for x in row["truth"] if x["label"] == cls]
                hits = [x for x in row[model] if x["label"] == cls]
                result = counts(truth, hits, row["size"][::-1])
                stats = {key: result[key] for key in ("tp", "fp", "fn")}
                row["stats"][model][cls] = stats
                totals[row["group"], cls, model].update(stats)
    for (group, cls, model), values in totals.items():
        group_scores = scores["groups"][group][cls]
        if set(group_scores) != set(models):
            raise ValueError(
                f"Models disagree between frames and scores for {group}/{cls}"
            )
        expected = group_scores[model]
        if any(expected[key] != value for key, value in values.items()):
            raise ValueError(
                f"Frame totals disagree with scores for {group}/{cls}/{model}"
            )

    curves = folder / "curves.json"
    if curves.exists():
        extra = json.loads(curves.read_text())
        if (
            extra["sha256"] != scores["sha256"]
            or extra["iou"] != scores["iou"]
            or extra["minimum"] != 0.01
            or extra["frames_sha256"] != digest(folder / "frames.json")
        ):
            raise ValueError("Stale confidence curves")
        for panel in extra["panels"].values():
            for values in panel["models"].values():
                values["points"] = display_points(values["points"])
        scores["curves"] = extra["panels"]
    payload = json.dumps(
        {"scores": scores, "rows": rows}, separators=(",", ":"), allow_nan=False
    )
    html = TEMPLATE.read_text().replace("/*RESULTS*/", payload.replace("<", "\\u003c"))
    output = folder / "review.html"
    output.write_text(html, encoding="utf-8")
    return output


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    print(build(parser.parse_args().folder))
