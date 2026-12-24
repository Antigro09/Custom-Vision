"""Compare a shared detector against frozen V8 on the private broad replay.

Run from Custom-Vision with .venv-export/bin/python -m scripts.check_fuel_replay
--candidate models/trial/last.onnx --output data/room-motion/replay.json.
Both exports need their JSON sidecars. Scores are individual boxes before
grouping or tracking. Only explicitly annotated classes can earn a TP, FP or FN.
"""

import argparse
import json
import os
from collections import Counter, defaultdict
from copy import deepcopy
from pathlib import Path

import cv2
import numpy as np

from custom_vision.objects import _RGBTensorPacker, decode_yolo_output, letterbox
from custom_vision.robot_tracks import RobotTracks
from scripts.compare_joint import SIZE, load_engine, unmatched
from scripts.joint_data import NAMES, digest
from scripts.mounted_report import ratios

REFERENCE = Path("data/joint-v8-replay/frames.json")
REFERENCE_SHA = "1011a27bf880b4a4436a925410bea9b8a2213668c315dfd871a55a1a33802b06"
BASE = Path("models/bench-v8/v8.onnx")
BASE_SHA = "e5ee67549d209a8d3d56cba9e8e3ec854b4f4e2e96d90620c586baeb762ceb86"
CONFIDENCE, NMS, MATCH = 0.25, 0.45, 0.50
BOX_ATOL, SCORE_ATOL = 1e-3, 1e-5


def source():
    if digest(REFERENCE) != REFERENCE_SHA:
        raise ValueError("Frozen V8 replay index changed")
    return json.loads(REFERENCE.read_text())


def read_image(row):
    path = (REFERENCE.parent / row["file"]).resolve()
    if (
        not path.is_relative_to(REFERENCE.parent.parent.resolve())
        or digest(path) != row["sha256"]
    ):
        raise ValueError(f"Replay image changed: {path}")
    image = cv2.imread(str(path))
    if image is None or list(image.shape[1::-1]) != row["size"]:
        raise ValueError(f"Unreadable replay image or unexpected resolution: {path}")
    return image


def compare(row, hits):
    """Keep losses visible even when the candidate recovers more than it loses."""
    for label in row["known"]:
        truth = [d["bbox_xyxy"] for d in row["truth"] if d["label"] == label]
        missed = {}
        for name, detections in hits.items():
            selected = [d for d in detections if d["label"] == label]
            missed[name] = unmatched(truth, selected, MATCH)
            tp = len(truth) - len(missed[name])
            yield (
                label,
                name,
                {
                    "frames": 1,
                    "tp": tp,
                    "fp": len(selected) - tp,
                    "fn": len(missed[name]),
                    "negative": int(not truth),
                    "alarm": int(not truth and bool(selected)),
                },
            )
        yield (
            label,
            "change",
            {
                "recovered": len(missed["v8"] - missed["candidate"]),
                "lost": len(missed["candidate"] - missed["v8"]),
            },
        )


def same_robots(hits):
    # Argmax can steal a robot box even if the raw robot logit never changed.
    def robots(rows):
        return sorted(
            [*d["bbox_xyxy"], d["confidence"]] for d in rows if d["label"] == "robot"
        )

    a, b = robots(hits["v8"]), robots(hits["candidate"])
    if len(a) != len(b):
        return False
    return not a or np.allclose(a, b, rtol=0, atol=[BOX_ATOL] * 4 + [SCORE_ATOL])


def run(candidate, rows, *, check_cold=False):
    if check_cold:
        from custom_vision.driveway.assist import TrackAssist, proposals

    paths = {"v8": BASE, "candidate": candidate}
    hashes = {"v8": BASE_SHA, "candidate": digest(candidate)}
    if digest(BASE) != BASE_SHA:
        raise ValueError("Expected the pinned V8 baseline")
    engines = {k: load_engine(path, NAMES, raw=True) for k, path in paths.items()}
    pack = _RGBTensorPacker((SIZE, SIZE), np.float32)
    totals = defaultdict(lambda: defaultdict(lambda: defaultdict(Counter)))
    parity = {
        "box_atol_px": BOX_ATOL,
        "robot_atol": SCORE_ATOL,
        "max_box_error_px": 0.0,
        "max_robot_error": 0.0,
        "raw_box_differences": [],
        "raw_robot_differences": [],
        "decoded_robot_differences": [],
        "weak_robot_differences": [],
    }
    tracker = RobotTracks()
    for idx, row in enumerate(rows):
        padded, trans = letterbox(read_image(row), SIZE)
        batch = pack.pack(padded)
        raw = {name: engine(batch, trans) for name, engine in engines.items()}
        if not all(np.isfinite(x).all() for x in raw.values()):
            raise ValueError(f"Nonfinite inference at frame {idx}")
        error = np.abs(raw["candidate"] - raw["v8"])
        box_error = float(error[:, :4].max())
        robot_error = float(error[:, 5].max())
        parity["max_box_error_px"] = max(parity["max_box_error_px"], box_error)
        parity["max_robot_error"] = max(parity["max_robot_error"], robot_error)
        if box_error > BOX_ATOL:
            parity["raw_box_differences"].append(idx)
        if robot_error > SCORE_ATOL:
            parity["raw_robot_differences"].append(idx)

        hits = {
            name: decode_yolo_output(x, NAMES, trans, CONFIDENCE, NMS)
            for name, x in raw.items()
        }
        if check_cold:
            # Unordered images have no prior track. Assert equality of every output
            # instead of fabricating a sequence from unrelated camera views.
            for name, strong in hits.items():
                observed = TrackAssist().update(
                    0.0, deepcopy(strong), proposals(raw[name], trans)
                )
                stripped = [
                    {k: v for k, v in d.items() if k != "assist_id"} for d in observed
                ]
                if stripped != strong:
                    raise ValueError(
                        f"Cold-start detection change for {name} on image {idx}"
                    )
        weak = {k: tracker.weak_candidates(x, trans) for k, x in raw.items()}
        if not same_robots(weak):
            parity["weak_robot_differences"].append(idx)
        if not same_robots(hits):
            parity["decoded_robot_differences"].append(idx)
        for label, key, counts in compare(row, hits):
            totals["all"][label][key].update(counts)
            totals[row["group"]][label][key].update(counts)
        if (idx + 1) % 250 == 0:
            print("Paired frames", idx + 1, flush=True)

    if any(digest(p) != hashes[k] for k, p in paths.items()):
        raise ValueError("Detector changed during replay")
    for group in totals.values():
        for scores in group.values():
            for name in paths:
                scores[name] = {**scores[name], **ratios(scores[name])}
    parity["passed"] = not any(
        parity[key] for key in parity if key.endswith("_differences")
    )
    return {
        "frames": len(rows),
        "cold_matches_v8": len(rows) if check_cold else None,
        "cold_matches_candidate": len(rows) if check_cold else None,
        "model_sha256": hashes,
        "thresholds": {"confidence": CONFIDENCE, "nms_iou": NMS, "match_iou": MATCH},
        "scores": totals.pop("all"),
        "groups": totals,
        "parity": parity,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--candidate", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument(
        "--check-cold",
        action="store_true",
        help="Check that Track assist preserves each detector’s cold-start detections",
    )
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Choose a new private output path")
    result = run(args.candidate, source(), check_cold=args.check_cold)
    result["reference_sha256"] = REFERENCE_SHA
    args.output.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    with open(
        args.output, "x", opener=lambda p, flags: os.open(p, flags, 0o600)
    ) as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write("\n")
    print(
        json.dumps({"scores": result["scores"], "parity": result["parity"]["passed"]})
    )


if __name__ == "__main__":
    main()
