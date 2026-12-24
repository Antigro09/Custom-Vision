"""Paired scoring on actual camera evidence. No labels enter model or track state."""

import base64
import json
import math
from collections import Counter

import numpy as np

from custom_vision.driveway.assist import TrackAssist, proposals
from custom_vision.driveway.session import replay
from custom_vision.objects import _RGBTensorPacker, decode_yolo_output, letterbox
from scripts.compare_joint import SIZE, assignments, load_engine
from scripts.joint_data import NAMES, digest
from scripts.train_fuel_motion import frame


def engine_pair(models):
    engines = {key: load_engine(path, NAMES, raw=True) for key, path in models.items()}
    pack = _RGBTensorPacker((SIZE, SIZE), np.float32)

    def run(image):
        padded, trans = letterbox(image, SIZE)
        batch = pack.pack(padded)
        raw = {key: engine(batch, trans) for key, engine in engines.items()}
        hits = {
            key: decode_yolo_output(x, NAMES, trans, 0.25, 0.45)
            for key, x in raw.items()
        }
        return hits, proposals(raw["v8"], trans)

    return run


def score_boxes(summary, truth, hits, fast=()):
    for key, detections in hits.items():
        stats = summary[key]
        selected = [d for d in detections if d["label"] == "fuel"]
        pairs = list(assignments(truth, selected))
        tp = sum(k is not None for _, k in pairs)
        stats.update(
            frames=1,
            tp=tp,
            fn=len(truth) - tp,
            fp=len(selected) - tp,
            both=int(len(truth) == 2 and tp == 2),
            negative=int(not truth),
            alarm=int(not truth and bool(selected)),
            fast=len(fast),
            fast_tp=sum(k in fast for _, k in pairs),
            assisted_tp=sum(
                bool(d.get("assisted")) and k is not None for d, k in pairs
            ),
            assisted_fp=sum(bool(d.get("assisted")) and k is None for d, k in pairs),
        )


def fast_indices(rects, i, mark):
    """Speed proxy in px per frame from neighbor on the same side of overlap, for scoring only."""

    def mid(box):
        a, b, x, y = box
        return ((a + x) / 2, (b + y) / 2)

    neighbor = i + (-1 if i < mark else 1)
    if str(neighbor) not in rects:
        neighbor = 2 * i - neighbor
    return [
        j
        for j, (a, b) in enumerate(
            zip(rects[str(i)], rects[str(neighbor)], strict=True)
        )
        if math.dist(mid(a), mid(b)) >= 25
    ]


def score_close(summary, centers, hits):
    if centers is None:
        return
    if len(centers) != 2 or math.dist(*centers) < 32:
        raise ValueError("Need two distinct manually localized centers or null")
    for key, ds in hits.items():
        fuels = [d for d in ds if d["label"] == "fuel"]
        n = sum(any(math.dist(d["center"], p) < 16 for d in fuels) for p in centers)
        summary[key].update(
            close_scored=1, close_both=int(n == 2), close_tp=n, close_fp=len(fuels) - n
        )


def sequences(root, out, run):
    labels = json.loads((out / "labels.json").read_text())
    data, get_jpeg = replay(root / "bench01")
    if data["incomplete"]:
        raise ValueError("Incomplete control clip")

    def bench():
        for i, r in enumerate(data["frames"]):
            yield r["t"], frame(get_jpeg, i)

    def solo():
        with (root / "solo.jsonl").open() as f:
            for line in f:
                row = json.loads(line)
                yield (
                    row["t"],
                    frame(
                        lambda _, encoded=row["jpg"]: base64.b64decode(
                            encoded, validate=True
                        ),
                        0,
                    ),
                )

    results = {}
    for name, frames in (("solo", solo()), ("bench01", bench())):
        tracking = TrackAssist()
        summary = {key: Counter() for key in ("v8", "candidate", "temporal")}
        skipped = 0
        for i, (t, image) in enumerate(frames):
            hits, weak = run(image)
            hits["temporal"] = tracking.update(t, hits["v8"], weak)
            truth = labels[name][str(i)]
            if truth is None:
                skipped += 1
                continue
            score_boxes(summary, truth, hits)
        if len(labels[name]) != summary["v8"]["frames"] + skipped:
            raise ValueError("Control label count mismatch")
        results[name] = {"scores": summary, "excluded": skipped}
    results["sha256"] = {
        p.name: digest(p)
        for p in (
            out / "labels.json",
            out / "centers.json",
            root / "solo.jsonl",
            root / "bench01/frames.mjpg",
            root / "bench01/frames.jsonl",
        )
    }
    return results


def score_lead(path, run, data, jpeg, first_window):
    """Fresh state on a labeled prefix disjoint from every marked pass."""
    truth = json.loads(path.read_text())
    if not truth or len(truth) > first_window:
        raise ValueError("Control clip would overlap a marked pass")
    summary = {k: Counter() for k in ("v8", "candidate", "temporal")}
    tracker = TrackAssist()
    for i in range(len(truth)):
        t = data["frames"][i]["t"]
        hits, weak = run(frame(jpeg, i))
        hits["temporal"] = tracker.update(t, hits["v8"], weak)
        if truth[str(i)] is not None:
            score_boxes(summary, truth[str(i)], hits)
    return {
        "scores": summary,
        "excluded": len(truth) - summary["v8"]["frames"],
        "label_sha256": digest(path),
    }
