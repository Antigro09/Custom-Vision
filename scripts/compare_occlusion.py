"""V8 replay with frozen settings. Compare identical inputs and tracking across versions."""

import argparse

import cv2

from scripts.compare_close import new_views, prior, run, stress
from scripts.compare_drive import FROZEN, PATHS, REPLAY, verify_models, video
from scripts.drive_data import challenge, motion
from scripts.joint_data import digest
from scripts.train_occlusion import OUTPUT, occlude
from scripts.turn_replay import turn

MODELS = {"v5": PATHS["v5"], "v7": PATHS["v7"], "v8": OUTPUT / "last.onnx"}
PINS = {
    "v5": FROZEN["v5"],
    "v7": FROZEN["v7"],
    "v8": "e5ee67549d209a8d3d56cba9e8e3ec854b4f4e2e96d90620c586baeb762ceb86",
}
OUT = REPLAY.parent / "joint-v8-replay"


def occluded():
    """Repeat Q67 confirmation with a synthetic foreground covering 30% of the widest visible robot."""
    folder = OUT.parent / "v8-occluded-inputs"
    folder.mkdir(exist_ok=True)
    for path, entry, stamp in motion(True):
        im = cv2.imread(str(path))
        boxes = entry.get("boxes")
        if boxes:
            a, _, c, _ = max(boxes, key=lambda b: b[2] - b[0])
            im, boxes = occlude(im, boxes, 0, round(a + 0.30 * (c - a)))
            entry = dict(entry, boxes=[list(map(float, b)) for b in boxes])
        p = folder / f"{entry['index']}.png"
        if not cv2.imwrite(str(p), im):
            raise OSError(p)
        yield p, dict(entry, sha256=digest(p)), stamp


def replay(panel):
    verify_models(MODELS, PINS)
    dest = OUT.parent / ("joint-v8-" + panel)
    if panel == "replay":
        run(MODELS, OUT, list(prior()) + list(new_views()))
    elif panel == "stress":
        stress(MODELS, output=OUT, references=(OUT,))
    elif panel == "challenge":
        run(MODELS, dest, challenge())
    else:
        stream = {
            "motion": motion(),
            "confirm": motion(True),
            "occluded": occluded(),
            "turn": turn(),
        }[panel]
        video(dest, paths=MODELS, frozen=PINS, stream=stream, group=panel)
    verify_models(MODELS, PINS)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "panels",
        nargs="+",
        choices=(
            "replay",
            "stress",
            "motion",
            "confirm",
            "occluded",
            "turn",
            "challenge",
        ),
    )
    for panel in ap.parse_args().panels:
        replay(panel)
