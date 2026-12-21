"""Verify the optional app tracker on individual frames and video, with and without FUEL grouping."""

import json

import cv2

from custom_vision.fuel_groups import group_fuel
from custom_vision.objects import ObjectPipeline
from scripts.check_joint_runtime import agrees, config_for
from scripts.close_viewer import load
from scripts.compare_close import ROOT
from scripts.compare_drive import CONFIRM, FROZEN, PATHS, VIDEO, verify_models
from scripts.drive_data import motion
from scripts.drive_profile import SPATIAL
from scripts.joint_data import digest


def same_tracks(expected, actual):
    def robots(hits):
        return {
            (r["robot_track_id"], r["temporal_recovery"]): r
            for r in hits
            if r["label"] == "robot"
        }

    a, b = robots(expected), robots(actual)
    return (
        agrees(expected, actual)
        and a.keys() == b.keys()
        and all(agrees([a[i]], [b[i]]) for i in a)
    )


def sources(folder, rows):
    if folder == SPATIAL:
        for r in rows:
            path = (folder / r["file"]).resolve()
            if not path.is_relative_to(ROOT.resolve()) or digest(path) != r["sha256"]:
                raise ValueError("Wrong source")
            yield r, path, 0.0, True
        return
    for (path, entry, stamp), r in zip(motion(folder == CONFIRM), rows, strict=True):
        if r["sha256"] != entry["sha256"] or r["stamp"] != stamp:
            raise ValueError("Video alignment")
        yield r, path, stamp, r["start"]


def check(group, folder, *, paths=PATHS, frozen=FROZEN, version="v7", source=sources):
    verify_models(paths, frozen)
    cv2.setNumThreads(2)
    scores, rows = load(folder)
    if scores["sha256"] != frozen:
        raise ValueError("Incorrect video predictions")
    cfg = config_for(paths[version], frozen[version], group)
    detector = ObjectPipeline(dict(cfg, temporal_robots=True))
    errors = []
    try:
        for i, (r, path, stamp, reset) in enumerate(source(folder, rows)):
            if reset:
                detector.robot_tracks.reset()
            hits = detector.process(cv2.imread(str(path)), captured=stamp)
            ref = r[version + ("_spatial" if folder == SPATIAL else "_tracks")]
            if group:
                ref = group_fuel(ref, *r["size"])
            if folder == SPATIAL:
                if any(h.get("temporal_recovery") for h in hits) or not agrees(
                    ref, hits
                ):
                    errors.append(i)
            elif not same_tracks(ref, hits):
                errors.append(r["index"])
    finally:
        detector.close()
    if errors:
        raise ValueError(f"Runtime differs on {errors}")
    return len(rows)


def validate(folder):
    result = {
        "individual": check(False, folder),
        "grouped": check(True, folder),
        "model": FROZEN["v7"],
    }
    (folder / "runtime.json").write_text(json.dumps(result, indent=2) + "\n")
    print(result)


if __name__ == "__main__":
    for folder in (SPATIAL, CONFIRM, VIDEO):
        validate(folder)
