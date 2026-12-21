"""Frozen multiscale features for the shared V5 detector. Training and dev only."""

from __future__ import annotations

import hashlib
import json
from dataclasses import asdict
from pathlib import Path

import cv2
import numpy as np

from custom_vision.objects import _RGBTensorPacker, letterbox
from scripts.compare_joint import SIZE
from scripts.joint_data import digest, labels
from scripts.train_mounted import BASE, PARENT, overlaps, parent, replay, unpack
from scripts.train_recall import additional

# Reuse intermediate activations of the neck, classifier and localization tower.
# No second trunk, crop inference, or extra camera reads.
TAPS = ("cv3.{}.0.0.conv", "cv3.{}.1.0.conv", "cv3.{}.2", "cv2.{}.2", "cv2.{}.1.conv")
LEVELS = (4096, 1024, 256)
CACHE_VERSION = "v5-a1"


def widths(i):
    return (64 << i, 64, 64, 16, 16)


def taps(model, level):
    out = []
    for tap in TAPS:
        name = f"model.23.{tap.format(level)}.weight"
        (node,) = [n for n in model.graph.node if name in n.input]
        out.append(node.input[0])
    return out


def extractor(base):
    import onnx
    import onnxruntime as ort

    model = parent(base)
    for i in range(3):
        for name, c in zip(taps(model, i), widths(i), strict=True):
            model.graph.output.append(
                onnx.helper.make_tensor_value_info(
                    name, onnx.TensorProto.FLOAT, [1, c, 64 >> i, 64 >> i]
                )
            )
    options = ort.SessionOptions()
    options.intra_op_num_threads = 4
    options.inter_op_num_threads = 1
    options.add_session_config_entry("session.intra_op.allow_spinning", "0")
    session = ort.InferenceSession(
        model.SerializeToString(), options, providers=["CPUExecutionProvider"]
    )
    name = session.get_inputs()[0].name
    packer = _RGBTensorPacker((SIZE, SIZE), np.float32)

    def run(frame):
        image, transform = letterbox(frame, SIZE)
        raw, *features = session.run(None, {name: packer.pack(image)})
        n = len(TAPS)
        planes = [
            np.concatenate(
                [a.reshape(a.shape[1], -1) for a in features[i * n : (i + 1) * n]]
            ).T
            for i in range(3)
        ]
        return raw, planes, transform

    return run


def examples(root, mode):
    if mode == "replay":
        for p, rows in replay(root):
            yield p, rows, "replay"
    elif mode in ("aux", "restore"):
        for p, rows, dev in additional(root):
            if dev == (mode == "aux"):
                yield p, rows, mode
    elif mode == "broadcast":
        pilot = root / "robots-public-v1"
        for rec in json.loads((pilot / "manifest.json").read_text()):
            if rec["split"] == "val":
                path = pilot / "images/val" / (rec["id"] + ".jpg")
                if digest(path) != rec["sha256"]:
                    raise ValueError(path)
                yield (
                    path,
                    labels(pilot / "labels/val" / (path.stem + ".txt"), robot=True),
                    mode,
                )
    else:
        raise ValueError(mode)


def mono(frame):
    return cv2.cvtColor(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), cv2.COLOR_GRAY2BGR)


def targets(raw, transform, truth):
    xy, wh = raw[0, :2].T, raw[0, 2:4].T
    coords = transform.restore_boxes(np.c_[xy - wh / 2, xy + wh / 2])
    quality = np.zeros(len(coords), np.float32)
    assignment = np.full(len(coords), -1, np.int32)
    for i, box in enumerate(truth):
        iou = overlaps(coords, [box])
        better = iou > quality
        assignment[better] = i
        quality[better] = iou[better]
    return quality, assignment


def write_view(path, run, frame, truth, seed, dense):
    raw, planes, trans = run(frame)
    quality, assignment = targets(raw, trans, truth)
    # Keep localized misses regardless of V2 confidence. Replay also includes
    # empty scenes, low-scoring background at every scale, and hard negatives.
    mask = (quality >= 0.20) | (raw[0, 5] > 0.00015)
    if dense:
        mask[:] = True
    else:
        mask |= np.random.default_rng(seed).random(len(mask)) < 0.052
    result = {}
    start = 0
    for i, feats in enumerate(planes):
        end = start + LEVELS[i]
        result[f"p{i}"] = np.ascontiguousarray(
            feats[mask[start:end]], dtype=np.float32 if dense else np.float16
        )
        start = end
    result.update(
        raw=raw[0][:, mask],
        idx=np.flatnonzero(mask).astype(np.int16),
        quality=quality[mask],
        assignment=assignment[mask],
        truth=np.asarray(truth, np.float32).reshape(-1, 4),
        trans=json.dumps(asdict(trans)),
    )
    with path.with_suffix(".tmp").open("wb") as f:
        np.savez(f, **result)
    path.with_suffix(".tmp").replace(path)


def key_for(path, rows, group, name, dense):
    key = json.dumps([digest(path), rows, group, name, CACHE_VERSION, PARENT, dense])
    return hashlib.sha256(key.encode()).hexdigest()


def cache(root, run, data, name, variants=None, dense=False, *, location=None):
    dest = (location or root / "v5-cache") / name
    dest.mkdir(exist_ok=True, parents=True)
    records = []
    manifest = dest / "index.json"
    trusted = {}
    if manifest.exists():
        trusted = {r["file"]: r.get("sha256") for r in json.loads(manifest.read_text())}
    for i, (p, rows, group) in enumerate(data):
        frame, truth = unpack(p, rows)
        code = key_for(p, rows, group, name, dense)
        seed = int(code[:8], 16)
        images = [(frame, truth)] if variants is None else variants(frame, truth, seed)
        for j, (img, gt) in enumerate(images):
            path = dest / f"{code}-{j}.npz"
            if (
                not path.exists()
                or not trusted.get(path.name)
                or digest(path) != trusted[path.name]
            ):
                write_view(path, run, img, gt, seed + j, dense and j == 0)
            records.append(
                {
                    "file": path.name,
                    "sha256": digest(path),
                    "group": group,
                    "view": j,
                    "image": str(p.resolve().relative_to(root.resolve())),
                }
            )
        if (i + 1) % 100 == 0:
            print(name, i + 1, "originals", len(records), "views", flush=True)
    manifest.with_suffix(".tmp").write_text(json.dumps(records, indent=1) + "\n")
    manifest.with_suffix(".tmp").replace(manifest)
    print(name, len(records), "views", flush=True)
    return manifest


def perturbed(frame, truth, rng, mirror=False, large=False):
    """Vary apparent range, lateral truncation, blur and lighting on training frames."""
    h, w = frame.shape[:2]
    is_gray = rng.random() < 0.65
    scale = rng.uniform(1.1, 2.8) if large else rng.uniform(0.77, 1.52)
    center = np.array([w, h]) * 0.5
    if large and truth:
        a, b, c, d = truth[rng.integers(len(truth))]
        center = np.array([(a + c) * 0.5, (b + d) * 0.5])
    gain = rng.uniform(0.58, 1.32)
    target = np.array([w, h]) * (0.5 + rng.uniform(-0.16, 0.16, size=2))
    dx, dy = target - center * scale
    if large:
        dx, dy = np.maximum([w * (1 - scale), h * (1 - scale)], np.minimum(0, [dx, dy]))
    img = cv2.warpAffine(
        frame,
        np.array([[scale, 0, dx], [0, scale, dy]]),
        (w, h),
        borderValue=(114,) * 3,
    )
    if is_gray:
        img = mono(img)
    img = np.clip(img.astype(np.float32) * gain + rng.uniform(-14, 14), 0, 255).astype(
        np.uint8
    )
    if rng.random() < 0.55:
        size = int(rng.choice([3, 5, 7]))
        img = cv2.blur(img, (size, 1) if rng.random() < 0.7 else (1, size))
    gt = []
    for a, b, c, d in truth:
        x, y = max(0, a * scale + dx), max(0, b * scale + dy)
        r, t = min(w, c * scale + dx), min(h, d * scale + dy)
        if r - x >= 2 and t - y >= 2:
            gt.append([x, y, r, t])
    if mirror:
        img = cv2.flip(img, 1)
        gt = [[w - r, y, w - x, t] for x, y, r, t in gt]
    return img, gt


def augment_mount(frame, truth, seed):
    yield frame, truth
    w = frame.shape[1]
    yield cv2.flip(frame, 1), [[w - c, b, w - a, d] for a, b, c, d in truth]
    rng = np.random.default_rng(seed)
    for i in range(10):
        yield perturbed(frame, truth, rng, i % 2 == 1, large=i >= 8)


def augment_field(frame, truth, seed):
    yield perturbed(
        frame, truth, np.random.default_rng(seed), seed % 2 == 1, large=True
    )


def augment_replay(frame, truth, seed):
    yield frame, truth
    yield from augment_field(frame, truth, seed)


def augment_blur(frame, truth, seed):
    """Extra training material for the optional motion experiment, in source pixels."""
    for pixels in (3, 5, 7):
        yield cv2.blur(frame, (pixels, 1)), truth


def plan(root, splits):
    """Fixed roles, augmentation and precision for all training and development sources."""
    from scripts.robot_sources import TRAINING, extra_examples

    for mode in ("replay", "restore"):
        yield mode, examples(root, mode), None, False
        yield "zoom-" + mode, examples(root, mode), augment_field, False
    for mode in ("broadcast", "aux"):
        yield mode, examples(root, mode), None, True
    for name, folder in {"old-mount": None, **TRAINING}.items():
        group = [
            row
            for row in splits["fit"]
            if (
                row[0].parent.parent.name == folder
                if folder
                else row[0].parent.parent.name not in TRAINING.values()
            )
        ]
        if not group:
            raise ValueError(f"No frames for {name}")
        yield name, group, augment_mount, True
    yield "jackson", splits["dev"], None, True
    yield "extra", extra_examples(root), augment_replay, False


def check_index(root, path, rows, name, variants, dense):
    """Re-derive every authorized cache key. Reject stale, reordered or injected views."""
    records = json.loads(path.read_text())
    expected = {
        None: 1,
        augment_field: 1,
        augment_mount: 12,
        augment_replay: 2,
        augment_blur: 3,
    }[variants]
    cursor = 0
    for p, label_rows, group in rows:
        key = key_for(p, label_rows, group, name, dense)
        image = str(p.resolve().relative_to(root.resolve()))
        for i in range(expected):
            if cursor == len(records):
                raise ValueError(f"Incomplete cache for {name}")
            entry = records[cursor]
            if (
                entry["file"] != f"{key}-{i}.npz"
                or entry["group"] != group
                or entry["view"] != i
                or entry["image"] != image
            ):
                raise ValueError(
                    f"Stale or unauthorized training input in {path} at row {cursor}"
                )
            cursor += 1
    if not cursor or cursor != len(records):
        raise ValueError(f"Unexpected cache length for {name}")
    return {"views": cursor, "sha256": digest(path)}


def check_cache(root, dest, splits):
    return {
        name: check_index(root, dest / name / "index.json", rows, name, variants, dense)
        for name, rows, variants, dense in plan(root, splits)
    }


def prepare(root, dest, base=BASE):
    from scripts.robot_sources import verify_inputs

    cv2.setNumThreads(1)
    splits = verify_inputs(root)
    run = extractor(base)
    for name, rows, variants, dense in plan(root, splits):
        cache(root, run, rows, name, variants, dense, location=dest)
    check_cache(root, dest, splits)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path("data"))
    parser.add_argument("--cache", type=Path, default=Path("data/v5-release-cache"))
    parser.add_argument("--base", type=Path, default=BASE)
    args = parser.parse_args()
    prepare(args.root, args.cache, args.base)
