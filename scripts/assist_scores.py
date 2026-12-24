"""Paired scoring on actual camera evidence. No labels enter model or track state."""

import base64
import json
import math
from collections import Counter

import numpy as np

from custom_vision.driveway.assist import MotionConfirmation, TrackAssist, proposals
from custom_vision.driveway.session import replay
from custom_vision.objects import _RGBTensorPacker, decode_yolo_output, letterbox
from scripts.check_fuel_replay import same_robots
from scripts.compare_joint import SIZE, assignments, load_engine
from scripts.joint_data import NAMES, digest
from scripts.train_fuel_motion import frame

ASSIST_PARENTS = {"temporal": "v8", "combined": "candidate"}


def shared_outputs(models):
    """Read the original FUEL scores already computed inside the frozen motion export."""
    import onnx
    import onnxruntime as ort

    path = models["candidate"]
    meta = json.loads(path.with_suffix(".json").read_text())
    if (
        meta["onnx_sha256"] != digest(path)
        or meta["parent_onnx_sha256"] != digest(models["v8"])
        or meta["labels"] != NAMES
        or meta["input_size"] != [SIZE, SIZE]
    ):
        raise ValueError("Wrong motion export or parent")
    model = onnx.load(path)
    graph = model.graph
    if len(graph.output) != 1 or list(graph.node[-1].input[1:]) != [
        "roll.fuel",
        "selected_robot",
    ]:
        raise ValueError("Expected guarded FUEL and robot outputs")
    graph.output.append(
        onnx.helper.make_tensor_value_info(
            "v2_fuel", onnx.TensorProto.FLOAT, [1, 1, 5376]
        )
    )
    onnx.checker.check_model(model)
    options = ort.SessionOptions()
    options.intra_op_num_threads = 4
    options.inter_op_num_threads = 1
    options.add_session_config_entry("session.intra_op.allow_spinning", "0")
    session = ort.InferenceSession(
        model.SerializeToString(), options, providers=["CPUExecutionProvider"]
    )
    name = session.get_inputs()[0].name

    def run(batch, _):
        candidate, fuel = session.run(None, {name: batch})
        v8 = candidate.copy()
        v8[:, 4:5] = fuel
        return {"v8": v8, "candidate": candidate}

    return run


def engine_pair(models, *, shared=False):
    if shared:
        infer = shared_outputs(models)
    else:
        engines = {
            key: load_engine(path, NAMES, raw=True) for key, path in models.items()
        }

        def infer(batch, trans):
            return {key: engine(batch, trans) for key, engine in engines.items()}

    pack = _RGBTensorPacker((SIZE, SIZE), np.float32)

    def run(image):
        padded, trans = letterbox(image, SIZE)
        batch = pack.pack(padded)
        raw = infer(batch, trans)
        if not all(np.isfinite(x).all() for x in raw.values()):
            raise ValueError("Non-finite detector output")
        hits = {
            key: decode_yolo_output(x, NAMES, trans, 0.25, 0.45)
            for key, x in raw.items()
        }
        return hits, {key: proposals(x, trans) for key, x in raw.items()}

    return run


def score_boxes(summary, truth, hits, fast=()):
    matches = {}
    for key, detections in hits.items():
        stats = summary[key]
        selected = [d for d in detections if d["label"] == "fuel"]
        pairs = list(assignments(truth, selected))
        matches[key] = {k for _, k in pairs if k is not None}
        tp = len(matches[key])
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
    for key in ("combined", "confirmed"):
        if key not in matches or "temporal" not in matches:
            continue
        original, trial = matches["temporal"], matches[key]
        summary[key].update(gained=len(trial - original), lost=len(original - trial))
    return {key: len(indices) for key, indices in matches.items()}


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
    matches = {}
    for key, ds in hits.items():
        fuels = [d for d in ds if d["label"] == "fuel"]
        n = sum(any(math.dist(d["center"], p) < 16 for d in fuels) for p in centers)
        matches[key] = n
        summary[key].update(
            close_scored=1, close_both=int(n == 2), close_tp=n, close_fp=len(fuels) - n
        )
    return matches


def check_robot_outputs(hits):
    """A FUEL recovery must never alter either detector’s robot observations."""
    if not same_robots(hits):
        raise ValueError("Different robot outputs for the two detectors")
    for name, parent in {**ASSIST_PARENTS, "confirmed": "v8"}.items():
        if not same_robots({"v8": hits[parent], "candidate": hits[name]}):
            raise ValueError(f"Robot outputs changed in {name}")


def score_sequence(frames, labels, run):
    """Reset both histories at each clip boundary. Score only labeled frames."""
    trackers = {key: TrackAssist() for key in ASSIST_PARENTS}
    verifier = MotionConfirmation()
    confirmed = TrackAssist()
    summary = {key: Counter() for key in ("v8", "candidate", *trackers, "confirmed")}
    skipped = 0
    for i, t, image in frames:
        hits, weak = run(image)
        for name, parent in ASSIST_PARENTS.items():
            hits[name] = trackers[name].update(t, hits[parent], weak[parent])
        hits["confirmed"] = confirmed.update(t, verifier.update(t, hits), weak["v8"])
        check_robot_outputs(hits)
        truth = labels[str(i)]
        if truth is None:
            skipped += 1
            continue
        score_boxes(summary, truth, hits)
    if len(labels) != summary["v8"]["frames"] + skipped:
        raise ValueError("Control label count mismatch")
    return {"scores": summary, "excluded": skipped}


def pooled_scores(summary, controls):
    """Keep the original box-scored subset fixed. Never pool overlap or later checks."""
    totals = {}
    for key, scored in summary.items():
        counts = Counter(scored)
        for name in ("lead", "solo", "bench01"):
            counts.update(controls[name]["scores"][key])
        totals[key] = {
            field: counts[field]
            for field in ("tp", "fp", "fn", "frames", "assisted_tp", "assisted_fp")
        }
        if key in ("combined", "confirmed"):
            totals[key].update(gained=counts["gained"], lost=counts["lost"])
    return totals


def sequences(root, out, run):
    labels = json.loads((out / "labels.json").read_text())
    data, get_jpeg = replay(root / "bench01")
    if data["incomplete"]:
        raise ValueError("Incomplete control clip")

    def bench():
        for i, r in enumerate(data["frames"]):
            yield i, r["t"], frame(get_jpeg, i)

    def solo():
        with (root / "solo.jsonl").open() as f:
            for i, line in enumerate(f):
                row = json.loads(line)
                yield (
                    i,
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
        results[name] = score_sequence(frames, labels[name], run)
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
    return score_segment(path, truth, run, data, jpeg, 0)


def score_segment(path, truth, run, data, jpeg, start):
    frames = (
        (i, data["frames"][i]["t"], frame(jpeg, i))
        for i in range(start, start + len(truth))
    )
    report = score_sequence(frames, truth, run)
    report["label_sha256"] = digest(path)
    return report


def score_extra(path, run, data, jpeg, passes, lead_length):
    """One extra contiguous span of the recording, outside all the original windows."""
    truth = json.loads(path.read_text())
    indices = sorted(int(k) for k in truth)
    if not indices or indices != list(range(indices[0], indices[-1] + 1)):
        raise ValueError("Expected one contiguous extra clip")
    if (
        indices[0] < lead_length
        or indices[-1] >= len(data["frames"])
        or any(
            indices[0] <= p["mark"] + 17 and indices[-1] >= p["mark"] - 19
            for p in passes
        )
    ):
        raise ValueError("Extra clip outside recording or overlapping earlier frames")
    return score_segment(path, truth, run, data, jpeg, indices[0])
