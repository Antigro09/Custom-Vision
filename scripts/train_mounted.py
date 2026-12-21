"""Retrain only the three robot classifiers of the pinned V2 joint detector."""

import argparse
import json
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

from custom_vision.objects import _RGBTensorPacker, decode_yolo_output, letterbox
from scripts.compare_joint import SIZE, boxes, counts
from scripts.joint_data import NAMES, digest, labels, reviewed
from scripts.prepare_robot_pilot import fingerprint

PARENT = "40573a4aa8e6bd45f02a7c94fcdaead8835a49b324968d6e9c0347480422588b"
BASE = Path("models/joint-bench/replay/last.onnx")
HEADS = [f"model.23.cv3.{i}.2" for i in range(3)]
DEV_GROUP = "jackson-2024"


def parent(path):
    import onnx

    if digest(path) != PARENT:
        raise ValueError("V3 requires the pinned V2 checkpoint")
    return onnx.load(path)


def extractor(path):
    """Expose the three feature planes for fitting only. No inference graph change."""
    import onnx
    import onnxruntime as ort

    m = parent(path)
    for i, name in enumerate(HEADS):
        (node,) = [n for n in m.graph.node if name + ".weight" in n.input]
        m.graph.output.append(
            onnx.helper.make_tensor_value_info(
                node.input[0], onnx.TensorProto.FLOAT, [1, 64, 64 >> i, 64 >> i]
            )
        )
    opts = ort.SessionOptions()
    opts.intra_op_num_threads = 4
    opts.inter_op_num_threads = 1
    opts.add_session_config_entry("session.intra_op.allow_spinning", "0")
    session = ort.InferenceSession(
        m.SerializeToString(), opts, providers=["CPUExecutionProvider"]
    )
    key = session.get_inputs()[0].name
    packer = _RGBTensorPacker((SIZE, SIZE), np.float32)

    def run(frame):
        padded, trans = letterbox(frame, SIZE)
        raw, *grids = session.run(None, {key: packer.pack(padded)})
        feats = np.concatenate([g.reshape(64, -1).T for g in grids])
        return raw, feats, trans

    return run


def overlaps(coords, truth):
    out = np.zeros(len(coords), dtype=np.float32)
    area = (coords[:, 2:] - coords[:, :2]).prod(axis=1)
    for x, y, r, b in truth:
        size = np.minimum(coords[:, 2:], [r, b]) - np.maximum(coords[:, :2], [x, y])
        intersection = size.clip(0).prod(axis=1)
        out = np.maximum(
            out, intersection / (area + (r - x) * (b - y) - intersection).clip(1e-6)
        )
    return out


def features(run, frame, truth):
    raw, feats, trans = run(frame)
    xy, wh = raw[0, :2].T, raw[0, 2:4].T
    coords = trans.restore_boxes(np.c_[xy - wh / 2, xy + wh / 2])
    quality = overlaps(coords, truth)
    score = raw[0, 5]
    take = (quality >= 0.35) | (score > 0.0005)
    # Also sample background across all three scales, including blank and padded regions.
    take[::37] = True
    level = np.searchsorted([4096, 5120], np.flatnonzero(take), side="right")
    return np.c_[feats[take], level, score[take], quality[take]].astype(np.float32)


def replay(root):
    folder = root / "joint-v2"
    for r in json.loads((folder / "manifest.json").read_text()):
        if r["split"] != "train" or r["coverage"] == "fuelonly":
            continue
        p = folder / r["image"]
        lab = folder / "labels/train" / (p.stem + ".txt")
        if digest(p) != r["sha256"] or digest(lab) != r["label_sha256"]:
            raise ValueError(p)
        yield p, labels(lab)


def unpack(path, rows):
    frame = cv2.imread(str(path))
    truth = [d["bbox_xyxy"] for d in boxes(rows, frame.shape) if d["label"] == "robot"]
    return frame, truth


def cache_replay(root, base, out):
    run = extractor(base)
    chunks = []
    for i, (p, rows) in enumerate(replay(root), 1):
        chunks.append(features(run, *unpack(p, rows)))
        if i % 250 == 0:
            print("Replayed", i, flush=True)
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("xb") as f:
        np.savez(
            f,
            data=np.concatenate(chunks),
            parent=PARENT,
            frames=len(chunks),
            manifest=digest(root / "joint-v2/manifest.json"),
        )


TRAIN = ("mounted-parallax-v3", "mounted-color-v3", "mounted-lab-v3")
HELD = ("mounted-field-v3", "mounted-scr-v3")


def partition(root, extra=(), *, additional_train=()):
    """Refuse leaks, including mirrors, without running either detector on holdouts."""
    prior = set()
    groups = set()
    for name in ("robots-public-v1", "joint-v2"):
        for r in json.loads((root / name / "manifest.json").read_text()):
            prior.add(int(r["phash"], 16))
            groups.add(r.get("event", r.get("group")))
    for name in ("mounted-v2", "mounted-extra-v2", "mixed-v2"):
        for path, _, _, r in reviewed(root / name):
            groups.add(r["group"])
            prior.add(fingerprint(cv2.imread(str(path))))
    for path in (root / "robots-external-v1/images").glob("*.jpg"):
        prior.add(fingerprint(cv2.imread(str(path))))
    splits = {}
    seen = {}
    result = {"fit": [], "dev": [], "test": []}
    held = HELD + tuple(extra)
    fit = TRAIN + tuple(additional_train)
    if len(set(held + fit)) != len(held + fit):
        raise ValueError("Repeated or crossed mount")
    for name in fit + held:
        for path, rows, scope, r in reviewed(root / name):
            group = r["group"]
            role = "test" if name in held else ("dev" if group == DEV_GROUP else "fit")
            if (
                scope != "both"
                or digest(path) != r["sha256"]
                or digest(root / name / r["label"]) != r["label_sha256"]
                or r["split"] != ("test" if role == "test" else "train")
                or group in groups
                or (r.get("event") and r["event"] in groups)
                or splits.setdefault(group, role) != role
            ):
                raise ValueError(f"Bad manifest or crossed group: {path}")
            frame = cv2.imread(str(path))
            for im in (frame, cv2.flip(frame, 1)):
                fp = fingerprint(im)
                if any((fp ^ h).bit_count() <= 7 for h in prior) or any(
                    (fp ^ h).bit_count() <= (3 if other == role else 7)
                    for h, other in seen.items()
                ):
                    raise ValueError(f"Near duplicate: {path}")
            seen[fingerprint(frame)] = role
            result[role].append((path, rows, group))
    if not all(result.values()):
        raise ValueError("Incomplete train / development / test splits")
    return result


def variants(frame, truth):
    """Include scale and exposure changes, with clipped boxes for partial targets."""
    h, w = frame.shape[:2]
    for scale, gain in ((1.0, 1.0), (1.25, 0.82), (0.80, 1.15)):
        dx, dy = (1 - scale) * w / 2, (1 - scale) * h / 2
        img = (
            frame
            if scale == 1
            else cv2.warpAffine(
                np.clip(frame * gain, 0, 255).astype(np.uint8),
                np.array([[scale, 0, dx], [0, scale, dy]]),
                (w, h),
                borderValue=(114,) * 3,
            )
        )
        gt = []
        for a, b, c, d in truth:
            x, y = max(0, a * scale + dx), max(0, b * scale + dy)
            r, t = min(w, c * scale + dx), min(h, d * scale + dy)
            if x < r and y < t:
                gt.append([x, y, r, t])
        yield img, gt
        yield cv2.flip(img, 1), [[w - c, b, w - a, d] for a, b, c, d in gt]


def fit(old, new, *, recall=False):
    """Regularized soft-target logistic refit, centered on V2's logits."""
    import torch
    import torch.nn.functional as F

    torch.set_num_threads(2)
    # A good localization should score well. Smooth the target around the IoU boundary.
    # Retain calibrated negatives from the broad replay, including empty-field frames.
    out = []
    for i in range(3):
        parts = []
        for data, weight in ((old, 0.35), (new, 0.65)):
            rows = torch.from_numpy(data[data[:, 64] == i])
            if not len(rows):
                raise ValueError("No anchors for a scale")
            x = torch.cat((rows[:, :64], torch.ones(len(rows), 1)), dim=1)
            p = rows[:, 65].clamp(1e-6, 1 - 1e-6)
            # Weight target quality by the teacher's confidence. Otherwise every
            # neighboring anchor near an object gets promoted to a positive.
            quality = ((rows[:, 66] - 0.32) / 0.32).clamp(0, 1)
            y = quality * (p * 6).clamp(max=0.9)
            if recall:
                # Give low-confidence localizations more credit without making
                # every box with high overlap a positive target.
                y = quality * (2.1 * p.pow(0.58)).clamp(max=0.92)
            if data is old:
                mix = 0.2 if recall else 0.4
                y = (1 - mix) * p + mix * y
            parts.append(
                (x, torch.logit(p), y, weight / max(1, float(y.sum() + p.sum())))
            )
        delta = torch.zeros(65, requires_grad=True)
        opt = torch.optim.LBFGS([delta], max_iter=70, line_search_fn="strong_wolfe")

        def loss(opt=opt, delta=delta, parts=parts):
            opt.zero_grad()
            objective = 0.018 * delta.square().sum()
            for x, prior, target, weight in parts:
                objective = objective + weight * F.binary_cross_entropy_with_logits(
                    prior + x @ delta, target, reduction="sum"
                )
            objective.backward()
            return objective

        opt.step(loss)
        out.append(delta.detach().numpy())
    return np.stack(out)


def validation(root, dev, run, delta):
    for path, rows, _ in dev:
        im, truth = unpack(path, rows)
        yield "onboard", truth, im.shape, run(im), delta
    pilot = root / "robots-public-v1"
    for rec in json.loads((pilot / "manifest.json").read_text()):
        if rec["split"] != "val":
            continue
        p = pilot / "images/val" / (rec["id"] + ".jpg")
        if digest(p) != rec["sha256"]:
            raise ValueError(p)
        im, truth = unpack(
            p, labels(pilot / "labels/val" / (p.stem + ".txt"), robot=True)
        )
        yield "broadcast", truth, im.shape, run(im), delta


def folds(root, splits, run, old, samples, delta, *, recall=False):
    """Fit without each source group, then evaluate its original images once."""
    for holdout in sorted(samples):
        others = np.concatenate([x for g, x in samples.items() if g != holdout])
        local = fit(old, others, recall=recall)
        for path, rows, group in splits["fit"]:
            if group == holdout:
                im, truth = unpack(path, rows)
                yield "onboard", truth, im.shape, run(im), local
    yield from validation(root, splits["dev"], run, delta)


def select(dev, delta):
    """Use only validation detections to pick how far to move from the parent."""
    grid = [
        (a, b)
        for a in (0, 0.25, 0.5, 0.75, 1.0)
        for b in (-1.2, -1.05, -0.90, -0.75, -0.6, -0.45, -0.3, -0.15, 0, 0.15, 0.3)
    ]
    totals = [{"onboard": Counter(), "broadcast": Counter()} for _ in grid]
    for name, truth, shape, (raw, feats, mapping), local in dev:
        offset = np.concatenate(
            [
                feats[start:stop] @ local[i, :64] + local[i, 64]
                for i, (start, stop) in enumerate(
                    ((0, 4096), (4096, 5120), (5120, 5376))
                )
            ]
        )
        p = raw[0, 5].clip(1e-7, 1 - 1e-7)
        logits = np.log(p / (1 - p))
        for (a, b), row in zip(grid, totals, strict=True):
            candidate = raw.copy()
            candidate[0, 5] = 1 / (1 + np.exp(-logits - a * offset - b))
            hits = decode_yolo_output(candidate, NAMES, mapping, 0.25, 0.45)
            row[name].update(
                counts(truth, [d for d in hits if d["label"] == "robot"], shape)
            )

    def f1(r):
        return 2 * r["tp"] / max(1, 2 * r["tp"] + r["fp"] + r["fn"])

    def score(row):
        return 0.5 * f1(row["onboard"]) + 0.5 * f1(row["broadcast"])

    summary = [
        dict(scale=a, bias=b, score=score(row), **row)
        for (a, b), row in zip(grid, totals, strict=True)
    ]
    # Guard against winning on a tiny drive by flooding the larger set with alarms.
    baseline = next(r["broadcast"] for r in summary if r["scale"] == r["bias"] == 0)
    best = max(
        (
            r
            for r in summary
            if r["broadcast"]["fp"] <= 1.05 * baseline["fp"]
            and r["broadcast"]["tp"] >= 0.99 * baseline["tp"]
        ),
        key=lambda r: r["score"],
    )
    update = delta * best["scale"]
    update[:, 64] += best["bias"]
    return update, summary, best


def extend_heads(model, delta):
    """Add one fitted robot filter per scale. Preserve both original filters."""
    from onnx import numpy_helper

    if delta.shape != (3, 65) or not np.isfinite(delta).all():
        raise ValueError("Invalid classifier update")
    params = {p.name: p for p in model.graph.initializer}
    for i, head in enumerate(HEADS):
        for suffix, change, shape in (
            (".weight", delta[i, :64], (2, 64, 1, 1)),
            (".bias", delta[i, 64:], (2,)),
        ):
            param = params[head + suffix]
            value = numpy_helper.to_array(param).copy()
            if value.shape != shape:
                raise ValueError(head)
            extra = value[1:2] + change.reshape(value[1:2].shape)
            value = np.concatenate((value, extra.astype(value.dtype)))
            param.CopyFrom(numpy_helper.from_array(value, name=param.name))
    return model


def guard_nodes(scores):
    """Protect V2 class selection for every anchor eligible to produce FUEL."""
    from onnx import helper, numpy_helper

    op = helper.make_node
    return [
        op(
            "Split",
            [scores],
            ["v2_fuel", "v2_robot", "refit_robot"],
            axis=1,
            name="SplitScores",
        ),
        op(
            "Constant",
            [],
            ["fuel_cut"],
            value=numpy_helper.from_array(np.array([0.25], np.float32)),
            name="FuelCut",
        ),
        op("Less", ["v2_fuel", "fuel_cut"], ["use_refit"], name="BelowFuelCut"),
        op(
            "Where",
            ["use_refit", "refit_robot", "v2_robot"],
            ["selected_robot"],
            name="ProtectFuel",
        ),
    ]


def apply_update(model, delta):
    """Keep a single convolution per scale and the same public two-class grid."""
    from onnx import numpy_helper

    extend_heads(model, delta)
    nodes = {n.name: n for n in model.graph.node}
    for i in range(3, 6):
        shape = nodes[f"/model.23/Constant_{i}"].attribute[0].t
        np.testing.assert_array_equal(numpy_helper.to_array(shape), [1, 2, -1])
        shape.CopyFrom(numpy_helper.from_array(np.array([1, 3, -1], np.int64)))
    last = model.graph.node.pop()
    if last.name != "/model.23/Concat_3":
        raise ValueError("Unexpected joint output")
    model.graph.node.extend(guard_nodes(last.input[1]))
    last.input[1:] = ["v2_fuel", "selected_robot"]
    model.graph.node.append(last)
    return model


def train(*, recall=False):
    import onnx

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path("data"))
    parser.add_argument("--base", type=Path, default=BASE)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    root, base, out = args.root, args.base, args.out
    cv2.setNumThreads(1)
    splits = partition(root)
    cache = root / "mounted-lab-v3/replay-bg.npz"
    if not cache.exists():
        cache_replay(root, base, cache)
    with np.load(cache, allow_pickle=False) as old:
        if old["parent"] != PARENT or old["manifest"] != digest(
            root / "joint-v2/manifest.json"
        ):
            raise ValueError("Rebuild the replay cache from the pinned inputs")
        old_rows = old["data"]
        replay_count = int(old["frames"])
    run = extractor(base)
    if recall:
        from scripts.train_recall import extra_cache, select_recall, views

        extra, n_extra = extra_cache(root, run)
        old_rows = np.concatenate((old_rows, extra))
        replay_count += n_extra
    grouped = {}
    for path, rows, group in splits["fit"]:
        for im, truth in (views if recall else variants)(*unpack(path, rows)):
            grouped.setdefault(group, []).append(features(run, im, truth))
    samples = {g: np.concatenate(items) for g, items in grouped.items()}
    raw_update = fit(old_rows, np.concatenate(list(samples.values())), recall=recall)
    cv = folds(root, splits, run, old_rows, samples, raw_update, recall=recall)
    if recall:
        update, grid, best = select_recall(root, run, cv, raw_update)
    else:
        update, grid, best = select(cv, raw_update)
    print("Validation", json.dumps(grid, indent=2))
    print("Selected", best)
    model = apply_update(parent(base), update)
    onnx.checker.check_model(model)
    out.mkdir(parents=True, exist_ok=False)
    target = out / "last.onnx"
    onnx.save(model, target)
    np.save(out / "update.npy", update)
    summary = {
        "replay": replay_count,
        "views": sum(map(len, grouped.values())),
        "groups": {s: Counter(r[2] for r in rows) for s, rows in splits.items()},
        "manifests": {n: digest(root / n / "approved.json") for n in TRAIN + HELD},
        "grid": grid,
        "selected": best,
    }
    (out / "training.json").write_text(json.dumps(summary, indent=2) + "\n")
    meta = json.loads(base.with_suffix(".json").read_text())
    meta.update(
        model_path=str(target.resolve()),
        parent_onnx_sha256=PARENT,
        onnx_sha256=digest(target),
        weights_sha256=digest(out / "update.npy"),
        weights_format="robot_classifier_delta_npy",
        fuel_guard_threshold=0.25,
        note="Private candidate. Apply update.npy to the pinned parent to reconstruct.",
    )
    target.with_suffix(".json").write_text(json.dumps(meta, indent=2) + "\n")


if __name__ == "__main__":
    train()
