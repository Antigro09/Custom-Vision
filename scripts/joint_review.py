"""Build a local-only review of identical frames, with optional earlier joint predictions."""

import argparse
import json
from pathlib import Path

from scripts.compare_joint import counts

TEMPLATE = Path(__file__).with_name("joint_review.html")


def build(folder, earlier=None):
    rows = json.loads((folder / "frames.json").read_text())
    scores = json.loads((folder / "scores.json").read_text())
    previous = json.loads((earlier / "frames.json").read_text()) if earlier else []
    if earlier and len(previous) != len(rows):
        raise ValueError("Review sets differ")
    for index, row in enumerate(rows):
        path = (folder / row["file"]).resolve()
        if not path.is_relative_to(folder.resolve().parent) or not path.is_file():
            raise ValueError("Images must stay within the private data folder")
        variants = ["separate", "joint"]
        if earlier:
            before = previous[index]
            if (
                any(
                    row[k] != before[k]
                    for k in ("group", "truth", "size", "known", "separate")
                )
                or Path(row["file"]).name != Path(before["file"]).name
            ):
                raise ValueError(
                    f"Different frames or reference predictions at {index}"
                )
            row["previous"] = before["joint"]
            variants.append("previous")
        row["stats"] = {}
        for key in variants:
            row["stats"][key] = {
                label: counts(
                    [d["bbox_xyxy"] for d in row["truth"] if d["label"] == label],
                    [d for d in row[key] if d["label"] == label],
                    row["size"][::-1],
                )
                for label in row["known"]
            }
    config = json.dumps(
        {"scores": scores, "rows": rows}, separators=(",", ":"), allow_nan=False
    )
    (folder / "review.html").write_text(
        TEMPLATE.read_text().replace("/*RESULTS*/", config.replace("<", "\\u003c"))
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    p.add_argument("--earlier", type=Path)
    args = p.parse_args()
    build(args.folder, args.earlier)
