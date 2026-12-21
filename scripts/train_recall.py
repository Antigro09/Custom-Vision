"""V4 scale-aware robot classifier training. Reuses V3's guarded two-class export."""

import json
from collections import Counter

import cv2
import numpy as np

from scripts.joint_data import digest, labels
from scripts.train_mounted import PARENT, features, unpack, variants


def additional(root):
    """Restore robot positives omitted from joint V2. Reserve a selection split by source."""
    old = root / "robots-public-v1"
    prior = {
        r["sha256"] for r in json.loads((root / "joint-v2/manifest.json").read_text())
    }
    picks = Counter()
    for r in sorted(
        json.loads((old / "manifest.json").read_text()), key=lambda r: r["sha256"]
    ):
        if (
            r["split"] != "train"
            or r["sha256"] in prior
            or r["source"] not in ("notes", "rf_frc")
        ):
            continue
        path = old / "images/train" / (r["id"] + ".jpg")
        rows = labels(old / "labels/train" / (r["id"] + ".txt"), robot=True)
        if digest(path) != r["sha256"] or len(rows) != r["count"]:
            raise ValueError(path)
        picks[r["source"]] += 1
        yield path, rows, picks[r["source"]] % 5 == 0


def extra_cache(root, run):
    path = root / "mounted-lab-v3/extra-robot.npz"
    key = (
        digest(root / "robots-public-v1/manifest.json")
        + digest(root / "joint-v2/manifest.json")
        + PARENT
    )
    if not path.exists():
        parts = []
        for p, rows, dev in additional(root):
            if dev:
                continue
            frame, truth = unpack(p, rows)
            if len(parts) % 2 == 0:
                frame = cv2.cvtColor(
                    cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), cv2.COLOR_GRAY2BGR
                )
            parts.append(features(run, frame, truth))
            if len(parts) % 250 == 0:
                print("Extra robot positives", len(parts), flush=True)
        with path.open("xb") as f:
            np.savez(f, key=key, frames=len(parts), data=np.concatenate(parts))
    with np.load(path, allow_pickle=False) as rec:
        if rec["key"] != key:
            raise ValueError("Rebuild extra robot cache")
        return rec["data"], int(rec["frames"])


def views(frame, truth):
    yield from variants(frame, truth)
    # Motion along either axis and low exposure on oblique robot passes.
    for kernel, gain in (((5, 1), 0.78), ((1, 5), 1.05)):
        blurred = cv2.convertScaleAbs(cv2.blur(frame, kernel), alpha=gain)
        yield blurred, truth


def selection_rows(root, run, cv, delta):
    yield from cv
    for path, rows, dev in additional(root):
        if dev:
            frame, truth = unpack(path, rows)
            yield "auxiliary", truth, frame.shape, run(frame), delta


def candidates():
    # A single global shift can suppress the coarse scale on the closest passes.
    yield (0, 0, 0), (0, 0, 0)
    for amount, fine in ((0.5, -0.6), (1.0, -1.3), (1.0, -1.05), (1.0, -0.85)):
        for mid in (-1.0, -0.65, -0.35, 0.0, 0.3):
            for coarse, bias in (
                (0, 0),
                (0.25, 0),
                (0.25, 0.25),
                (0.5, 0),
                (0.5, 0.25),
                (0.75, 0.35),
            ):
                yield (amount, 1.0, coarse), (fine, mid, bias)


def projected(row, settings):
    gain, bias = settings
    out = row * np.asarray(gain, dtype=np.float32)[:, None]
    out[:, 64] += bias
    return out


def choose(results):
    def score(stat, beta=1):
        q = beta**2
        return (
            (1 + q)
            * stat["tp"]
            / max(1, (1 + q) * stat["tp"] + stat["fp"] + q * stat["fn"])
        )

    for r in results:
        r["score"] = (
            0.65 * score(r["onboard"], 1.5)
            + 0.20 * score(r["auxiliary"])
            + 0.15 * score(r["broadcast"])
        )
    baseline = results[0]

    def acceptable(r):
        return (
            r["broadcast"]["tp"] >= 0.99 * baseline["broadcast"]["tp"]
            and r["broadcast"]["fp"] <= 1.10 * baseline["broadcast"]["fp"]
            and r["auxiliary"]["tp"] >= 0.98 * baseline["auxiliary"]["tp"]
            and r["auxiliary"]["large_tp"] >= 0.99 * baseline["auxiliary"]["large_tp"]
            and r["onboard"]["fp"] <= baseline["onboard"]["fp"]
        )

    return max(filter(acceptable, results), key=lambda r: r["score"])


def select_recall(root, run, cv, delta):
    from custom_vision.objects import decode_yolo_output
    from scripts.compare_joint import counts
    from scripts.joint_data import NAMES

    levels = np.repeat([0, 1, 2], [4096, 1024, 256])
    grid = list(candidates())
    results = [
        {
            "gain": a,
            "bias": b,
            "onboard": Counter(),
            "auxiliary": Counter(),
            "broadcast": Counter(),
        }
        for a, b in grid
    ]
    for name, truth, shape, (raw, feats, mapping), local in selection_rows(
        root, run, cv, delta
    ):
        shift = np.concatenate(
            [
                feats[start:stop] @ local[i, :64] + local[i, 64]
                for i, (start, stop) in enumerate(
                    ((0, 4096), (4096, 5120), (5120, 5376))
                )
            ]
        )
        # Evaluate only anchors that can cross the fixed threshold for this grid.
        # Absolute gain is at most one and the largest bias increase is .35.
        p = raw[0, 5].clip(1e-7, 1 - 1e-7)
        logits = np.log(p / (1 - p))
        take = (raw[0, 4] < 0.25) & (
            logits + np.maximum(shift, 0) + 0.35 >= np.log(0.25 / 0.75) - 1e-5
        )
        fixed = (raw[0, 4] >= 0.25) & (raw[0, 5] > raw[0, 4])
        keep = take | fixed
        # Removing FUEL-winning anchors here is safe because NMS is per class.
        idx = levels[keep]
        for r in results:
            candidate = raw[:, :, keep].copy()
            updates = (
                np.asarray(r["gain"])[idx] * shift[keep] + np.asarray(r["bias"])[idx]
            )
            candidate[0, 5] = np.where(
                fixed[keep], candidate[0, 5], 1 / (1 + np.exp(-logits[keep] - updates))
            )
            hits = decode_yolo_output(candidate, NAMES, mapping, 0.25, 0.45)
            r[name].update(
                counts(truth, [d for d in hits if d["label"] == "robot"], shape)
            )
    best = choose(results)
    return projected(delta, (best["gain"], best["bias"])), results, best


if __name__ == "__main__":
    from scripts.train_mounted import train

    train(recall=True)
