"""Fit one small-object FUEL filter from stationary two-ball crossings, offline only."""

import argparse
import itertools
import json
import os
from pathlib import Path

import cv2
import numpy as np

from custom_vision.driveway.session import replay
from custom_vision.robot_tracks import WEAK
from scripts.check_fuel_replay import BASE as V8
from scripts.check_fuel_replay import BASE_SHA, CONFIDENCE, source
from scripts.compare_joint import boxes
from scripts.joint_data import digest, labels, local
from scripts.train_mounted import BASE, HEADS, extractor, overlaps

GRID = 64 * 64
FLOOR = 0.025
RADIUS = 10


def windows(marks, n_fit, frames):
    """One-based marks, zero-based indices. Keep a buffer for tracking warmup."""
    if not 0 < n_fit < len(marks):
        raise ValueError("Reserve whole passes after fitting passes")
    if (
        any(b - a <= 36 for a, b in itertools.pairwise(marks))
        or marks[0] <= 18
        or marks[-1] + 18 > frames
    ):
        raise ValueError("Need disjoint 37-frame windows in capture order")
    return [
        {"mark": m, "split": "fit" if i < n_fit else "test"}
        for i, m in enumerate(marks)
    ]


def frame(jpeg, index):
    image = cv2.imdecode(np.frombuffer(jpeg(index), np.uint8), cv2.IMREAD_COLOR)
    if image is None or image.shape != (720, 1280, 3):
        raise ValueError(f"Invalid image at {index + 1}")
    return image


def yellow(image):
    """Provisional boxes for this fixed 720p indoor drill only. Review before fit."""
    mask = cv2.inRange(
        cv2.cvtColor(image[:310], cv2.COLOR_BGR2HSV), (13, 75, 65), (37, 255, 255)
    )
    mask = cv2.morphologyEx(
        mask, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
    )
    found = []
    for contour in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[
        0
    ]:
        x, y, w, h = cv2.boundingRect(contour)
        if (
            28 < w < 100
            and 0.72 < w / h < 1.6
            and cv2.contourArea(contour) > 0.42 * w * h
            and 80 < y + h / 2 < 232
            and 155 < x + w / 2 < 1130
        ):
            found.append([x, y, x + w, y + h])
    if len(found) != 2:
        raise ValueError(
            "Expected two separable yellow balls. Inspect the marked pass."
        )
    return sorted(found)


def prepare(clip, marks, n_fit, out):
    data, jpeg = replay(clip)
    if (
        data["incomplete"]
        or data["mode"] != "Stationary"
        or abs(data["frames"][-1]["t"] * 20 - len(data["frames"]) + 1)
        > 0.05 * len(data["frames"])
    ):
        raise ValueError("Expected complete stationary 20 Hz recording")
    passes = windows(marks, n_fit, len(data["frames"]))
    out.mkdir(mode=0o700, parents=True, exist_ok=False)
    for i, p in enumerate(passes, 1):
        tiles = []
        p["boxes"] = {}
        for step in range(-RADIUS, RADIUS + 1):
            k = p["mark"] - 1 + step
            im = frame(jpeg, k)
            # Never infer hidden labels or call a merged blob a single training target.
            if abs(step) > 1:
                rects = yellow(im)
                p["boxes"][str(k)] = rects
                for x, y, r, b in rects:
                    cv2.rectangle(im, (x, y), (r, b), (255, 202, 0), 2)
            tile = cv2.resize(
                im[40:255, 150:1130], (490, 108), interpolation=cv2.INTER_AREA
            )
            cv2.putText(
                tile,
                str(k + 1),
                (4, 16),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.46,
                (255, 255, 255),
                1,
            )
            tiles.append(tile)
        sheet = np.vstack(
            [np.hstack(tiles[j : j + 3]) for j in range(0, len(tiles), 3)]
        )
        if not cv2.imwrite(str(out / f"review-{i}.jpg"), sheet):
            raise OSError(out)
    (out / "passes.json").write_text(
        json.dumps(
            {
                "calibration": digest(clip / "manifest.json"),
                "video": digest(clip / "frames.mjpg"),
                "index": digest(clip / "frames.jsonl"),
                "passes": passes,
            },
            indent=2,
        )
    )


def checked(clip, out):
    data, jpeg = replay(clip)
    meta = json.loads((out / "passes.json").read_text())
    if (
        meta["calibration"] != digest(clip / "manifest.json")
        or meta["video"] != digest(clip / "frames.mjpg")
        or meta["index"] != digest(clip / "frames.jsonl")
        or data["incomplete"]
        or data["mode"] != "Stationary"
    ):
        raise ValueError("Recording mismatch")
    passes = meta["passes"]
    expected = windows(
        [p["mark"] for p in passes],
        sum(p["split"] == "fit" for p in passes),
        len(data["frames"]),
    )
    for p, q in zip(passes, expected, strict=True):
        keys = {
            str(p["mark"] - 1 + j) for j in range(-RADIUS, RADIUS + 1) if abs(j) > 1
        }
        if p["split"] != q["split"] or set(p["boxes"]) != keys:
            raise ValueError("Pass split or frame mismatch")
        for rects in p["boxes"].values():
            if len(rects) != 2 or not all(
                0 <= x < r <= 1280 and 0 <= y < b <= 720 for x, y, r, b in rects
            ):
                raise ValueError("Invalid two-ball labels")
    return data, jpeg, passes


def anchors(run, image, rects):
    raw, feats, trans = run(image)
    prob = raw[0, 4, :GRID]
    take = (prob >= FLOOR) & (prob < CONFIDENCE)
    xy = raw[0, :2, :GRID].T[take]
    wh = raw[0, 2:4, :GRID].T[take]
    coords = trans.restore_boxes(np.c_[xy - wh / 2, xy + wh / 2])
    quality = overlaps(coords, rects)
    return np.c_[feats[:GRID][take], prob[take], quality].astype(np.float32)


def negatives(run, folder):
    excluded = {v["sha256"] for v in source()}
    for row in json.loads((folder / "manifest.json").read_text()):
        if row["split"] != "train" or row["coverage"] != "both":
            continue
        image = local(folder, row["image"])
        lab = folder / "labels/train" / (image.stem + ".txt")
        if (
            digest(image) != row["sha256"]
            or digest(lab) != row["label_sha256"]
            or row["sha256"] in excluded
        ):
            raise ValueError("Changed training file or overlap with evaluation data")
        im = cv2.imread(str(image))
        truth = [
            b["bbox_xyxy"] for b in boxes(labels(lab), im.shape) if b["label"] == "fuel"
        ]
        a = anchors(run, im, truth)
        yield a[a[:, -1] < 0.45]


def examples(clip, out):
    _, jpeg, passes = checked(clip, out)
    run = extractor(BASE)
    train = [
        anchors(run, frame(jpeg, int(k)), truth)
        for p in passes
        if p["split"] == "fit"
        for k, truth in p["boxes"].items()
    ]
    old = list(negatives(run, Path("data/joint-v2")))
    print("Fit frames:", len(train), "replay frames:", len(old), flush=True)
    a = np.concatenate(train)
    return a[a[:, -1] >= 0.60], np.concatenate([a[a[:, -1] < 0.40], *old])


def fit(positive, negative):
    """Learn a residual on the frozen stride-8 logit with extra cost for false alarms."""
    import torch
    from torch.nn import functional as F

    if not len(positive) or not len(negative):
        raise ValueError("Need matching and background anchors")
    torch.set_num_threads(2)
    rows = torch.tensor(np.concatenate([positive, negative]), dtype=torch.float64)
    prior = torch.logit(rows[:, 64])
    delta = torch.zeros(65, dtype=torch.float64, requires_grad=True)
    opt = torch.optim.LBFGS([delta], max_iter=150, line_search_fn="strong_wolfe")

    def closure():
        opt.zero_grad()
        logit = prior + rows[:, :64] @ delta[:64] + delta[64]
        hits, misses = logit.split([len(positive), len(negative)])
        loss = (
            F.softplus(-hits).mean()
            + 8 * F.softplus(misses).mean()
            + 0.01 * delta.square().sum()
            + 2 * F.relu(misses + 1.6).square().sum()
        )
        loss.backward()
        return loss

    opt.step(closure)
    return delta.detach().numpy().astype(np.float32)


def adapt(model, delta):
    """Keep the original V8 robot guard intact. Only reconsider weak small FUEL boxes."""
    from onnx import helper, numpy_helper

    if delta.shape != (65,) or not np.isfinite(delta).all():
        raise ValueError("Invalid FUEL coefficients")
    graph = model.graph
    params = {v.name: numpy_helper.to_array(v) for v in graph.initializer}
    head = HEADS[0]
    (tap,) = [node.input[0] for node in graph.node if head + ".weight" in node.input]
    last = graph.node.pop()
    if list(last.input[1:]) != ["v2_fuel", "selected_robot"]:
        raise ValueError("Expected the V8 guarded output")

    def const(name, value):
        graph.initializer.append(numpy_helper.from_array(value, name=name))

    def node(op, name, *inputs, **attrs):
        graph.node.append(
            helper.make_node(op, list(inputs), [name], name=name, **attrs)
        )

    const("roll.w", params[head + ".weight"][:1] + delta[:64].reshape(1, 64, 1, 1))
    const("roll.b", params[head + ".bias"][:1] + delta[64:])
    const("roll.shape", np.array([1, 1, GRID], np.int64))
    const("roll.robot_cut", np.array([WEAK], np.float32))
    const("roll.floor", np.array([FLOOR], np.float32))
    const("roll.zero", np.zeros((1, 1, 5376 - GRID), np.float32))
    node("Conv", "roll.logits", tap, "roll.w", "roll.b", kernel_shape=[1, 1])
    node("Reshape", "roll.grid", "roll.logits", "roll.shape")
    node("Sigmoid", "roll.small", "roll.grid")
    node("Concat", "roll.scores", "roll.small", "roll.zero", axis=2)
    node("Max", "roll.best", "v2_fuel", "roll.scores")
    node("GreaterOrEqual", "roll.plausible", "v2_fuel", "roll.floor")
    node("Less", "roll.no_robot", "selected_robot", "roll.robot_cut")
    node("And", "roll.weak", "roll.plausible", "use_refit")
    node("And", "roll.allow", "roll.weak", "roll.no_robot")
    node("Where", "roll.fuel", "roll.allow", "roll.best", "v2_fuel")
    last.input[1] = "roll.fuel"
    graph.node.append(last)
    return model


def export(out, delta):
    import onnx

    if digest(V8) != BASE_SHA:
        raise ValueError("Expected pinned V8")
    model = adapt(onnx.load(V8), delta)
    onnx.checker.check_model(model)
    saved = out / "motion.onnx"
    with saved.open("xb") as f:
        f.write(model.SerializeToString())
    with (out / "delta.npy").open("xb") as f:
        np.save(f, delta)
    meta = json.loads(V8.with_suffix(".json").read_text())
    meta.update(
        model_path=saved.name,
        onnx_sha256=digest(saved),
        parent_onnx_sha256=BASE_SHA,
        weights_sha256=digest(out / "delta.npy"),
        weights_format="fuel_motion_delta_npy",
        training_sha256=digest(out / "passes.json"),
        replay_training_sha256=digest(Path("data/joint-v2/manifest.json")),
        robot_protection_threshold=WEAK,
        note="Offline trial. One FUEL filter for weak stride-8 proposals. Use at 0.25 only.",
    )
    with saved.with_suffix(".json").open("x") as f:
        json.dump(meta, f, indent=2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("clip", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--marks", type=int, nargs="+")
    parser.add_argument("--fit-passes", type=int)
    parser.add_argument("--fit-reviewed", action="store_true")
    args = parser.parse_args()
    os.umask(0o077)
    if args.fit_reviewed:
        if args.marks or args.fit_passes is not None:
            parser.error("Use reviewed pass manifest instead of new marks")
        export(args.out, fit(*examples(args.clip, args.out)))
    elif args.marks and args.fit_passes:
        prepare(args.clip, args.marks, args.fit_passes, args.out)
    else:
        parser.error(
            "Supply --marks and --fit-passes to prepare or --fit-reviewed to train"
        )


if __name__ == "__main__":
    main()
