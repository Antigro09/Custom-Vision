"""Build a side-by-side V5/V7/V8 replay using only checked local recordings."""

import json
from pathlib import Path

from scripts.close_viewer import load
from scripts.compare_close import NEW
from scripts.compare_drive import select, verify_models
from scripts.compare_occlusion import MODELS, OUT, PINS
from scripts.drive_viewer import group
from scripts.mounted_report import replay_panels


def panel(name, role="new"):
    folder = OUT.parent / ("joint-v8-" + name)
    info, rows = load(folder)
    if info["sha256"] != PINS:
        raise ValueError("Replay mismatch")
    if name == "challenge":
        return group(folder, rows, names=list(PINS), destination=OUT)
    names = [k + s for s in ("", "_spatial", "_tracks") for k in PINS]
    return group(folder, select(rows, role), video=True, names=names, destination=OUT)


def render():
    verify_models(MODELS, PINS)
    info, rows = load(OUT)
    if info["sha256"] != PINS:
        raise ValueError("Incorrect models")
    groups = replay_panels({r["group"] for r in rows})

    def images(keys, cls="robot"):
        return group(
            OUT,
            [r for r in rows if r["group"] in keys],
            cls,
            names=list(PINS),
            destination=OUT,
        )

    sets = {
        "onboard": images(groups["expanded"]),
        "confirm": panel("confirm"),
        "dev": panel("motion"),
        "old": panel("motion", "old"),
        "chassis": images(["bare-base-v5"]),
        "mixed": images(["practice-mixed-v5"]),
        "panorama": images(NEW),
        "snapshots": panel("challenge"),
        "fuel": images(groups["color_practice"], "fuel"),
        "occluded": panel("occluded"),
        "turn": panel("turn"),
    }
    payload = json.dumps(sets, separators=(",", ":"), allow_nan=False).replace(
        "<", "\\u003c"
    )
    (OUT / "index.html").write_text(
        Path(__file__)
        .with_name("drive_viewer.html")
        .read_text()
        .replace("__SETS__", payload)
    )
    print({k: len(v["frames"]) for k, v in sets.items()})


if __name__ == "__main__":
    render()
