"""Private, offline replay with matching rules shared by the benchmark."""

import json
import os
from pathlib import Path
from urllib.parse import quote

from scripts.compare_close import NEW, ROOT, paired
from scripts.compare_drive import CONFIRM, REPLAY, VIDEO, select
from scripts.compare_joint import assignments
from scripts.drive_profile import SNAPS, SPATIAL
from scripts.drive_report import MOVING, STILL, checked
from scripts.joint_data import digest
from scripts.mounted_report import replay_panels


def view(r, k, cls):
    truth = [d["bbox_xyxy"] for d in r["truth"] if d["label"] == cls]
    hits = [d for d in r[k] if d["label"] == cls]
    found = set()
    boxes = []
    for d, i in assignments(truth, hits):
        if i is not None:
            found.add(i)
        boxes.append(
            [
                d["bbox_xyxy"],
                "matched" if i is not None else "extra",
                d.get("robot_track_id"),
                d.get("temporal_recovery", False),
            ]
        )
    missing = [i for i in range(len(truth)) if i not in found]
    boxes.extend([truth[i], "miss", None, False] for i in missing)
    return {"boxes": boxes, "miss": missing}


def group(folder, rows, cls="robot", video=False, *, names=None, destination=REPLAY):
    if names is None:
        names = MOVING if video else STILL
    if any(cls not in r["known"] for r in rows):
        raise ValueError("Missing labels")
    pages = []
    for r in rows:
        path = (folder / r["file"]).resolve()
        if not path.is_relative_to(ROOT.resolve()) or digest(path) != r["sha256"]:
            raise ValueError("Replay source changed")
        pages.append(
            {
                "url": quote(os.path.relpath(path, destination)),
                "group": r["group"],
                "index": r.get("index"),
                "size": r["size"],
                "outputs": {k: view(r, k, cls) for k in names},
            }
        )
    return {
        "frames": pages,
        "stats": paired(rows, cls, names)["models"],
        "video": video,
    }


def render():
    _, rows = checked(SPATIAL, STILL)
    groups = replay_panels({r["group"] for r in rows})
    _, dev = checked(VIDEO, MOVING)
    _, confirm = checked(CONFIRM, MOVING)
    _, shots = checked(SNAPS, STILL)

    def panel(groups, cls="robot"):
        return group(SPATIAL, [r for r in rows if r["group"] in groups], cls)

    sets = {
        "onboard": panel(groups["expanded"]),
        "confirm": group(CONFIRM, select(confirm, "new"), video=True),
        "dev": group(VIDEO, select(dev, "new"), video=True),
        "old": group(VIDEO, select(dev, "old"), video=True),
        "chassis": panel(["bare-base-v5"]),
        "mixed": panel(["practice-mixed-v5"]),
        "panorama": panel(NEW),
        "snapshots": group(SNAPS, shots),
        "fuel": panel(groups["color_practice"], "fuel"),
    }
    payload = json.dumps(sets, separators=(",", ":"), allow_nan=False).replace(
        "<", "\\u003c"
    )
    target = REPLAY / "index.html"
    target.write_text(
        Path(__file__).with_suffix(".html").read_text().replace("__SETS__", payload)
    )
    print(target.resolve())


if __name__ == "__main__":
    render()
