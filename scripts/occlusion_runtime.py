"""Run the real desktop object pipeline and compare local IDs and measured detections."""

import json

from scripts.compare_occlusion import MODELS, OUT, PINS
from scripts.drive_runtime import check
from scripts.joint_data import digest

VIDEOS = ("confirm", "motion", "turn", "occluded")


def frames(folder, rows):
    last = None
    for r in rows:
        path = (folder / r["file"]).resolve()
        if (
            not path.is_relative_to(OUT.parent.resolve())
            or digest(path) != r["sha256"]
            or r["start"] != (last is None or r["index"] != last + 1)
        ):
            raise ValueError("Replay drift")
        yield r, path, r["stamp"], r["start"]
        last = r["index"]


if __name__ == "__main__":
    for panel in VIDEOS:
        folder = OUT.parent / ("joint-v8-" + panel)
        result = {"model": PINS["v8"]}
        for group, key in ((False, "individual"), (True, "grouped")):
            result[key] = check(
                group, folder, paths=MODELS, frozen=PINS, version="v8", source=frames
            )
        (folder / "runtime.json").write_text(json.dumps(result, indent=2) + "\n")
        print(panel, result, flush=True)
