"""Paired desktop comparison. Replay identical images and enforce FUEL parity."""

import argparse
import json
import os
import time
from collections import Counter, defaultdict

import cv2
import numpy as np

from custom_vision.objects import _RGBTensorPacker, decode_yolo_output, letterbox
from scripts.close_data import ROOT, examples
from scripts.compare_joint import SIZE, boxes, counts, load_engine, unmatched
from scripts.joint_data import NAMES, digest
from scripts.mounted_report import ratios, replay_panels
from scripts.train_close import MODEL, OLD, V5

REFERENCE = ROOT / "joint-v5-expanded"
REF_HASH = "7b5698e141415198eb3f9de207547ea2841d9e3178ae1b27d5b77ddf5ceb6088"
RESULT = ROOT / "joint-v6-final"
NEW = ("s1-360", "s7-360")


def prior():
    path = REFERENCE / "frames.json"
    if digest(path) != REF_HASH or digest(OLD / "last.onnx") != V5:
        raise ValueError("Changed V5 replay or baseline")
    for r in json.loads(path.read_text()):
        p = (REFERENCE / r["file"]).resolve()
        if not p.is_relative_to(ROOT.resolve()) or digest(p) != r["sha256"]:
            raise ValueError("Changed replay image")
        yield p, r


def new_views():
    folder = ROOT / "close-v6/panorama"
    if (
        digest(folder / "index.json")
        != "c609af5588be2ccbf37cc41eb8ffe35caea56054137a9204ff61c895918ed356"
    ):
        raise ValueError("Changed 360 review")
    for p, labels, g in examples(folder):
        im = cv2.imread(str(p))
        yield (
            p,
            {
                "group": g,
                "sha256": digest(p),
                "known": ["robot"],
                "truth": boxes(labels, im.shape),
                "size": list(im.shape[1::-1]),
            },
        )


def fuel(hits):
    return sorted(
        (r["bbox_xyxy"], r["confidence"]) for r in hits if r["label"] == "fuel"
    )


def replay(paths, items, out, *, condition="reference"):
    engines = {k: load_engine(v, NAMES, raw=True) for k, v in paths.items()}
    order = list(engines)
    times = defaultdict(list)
    packer = _RGBTensorPacker((SIZE, SIZE), np.float32)
    for index, (path, r) in enumerate(items):
        im = cv2.imread(str(path))
        if list(im.shape[1::-1]) != r["size"]:
            raise ValueError("Unexpected resolution")
        padded, t = letterbox(im, SIZE)
        if condition != "reference":
            from scripts.stress_mounted import variants

            padded = dict(variants(padded))[condition]
        batch = packer.pack(padded)
        if not index:
            for _ in range(5):
                for f in engines.values():
                    f(batch, t)
        raw = {}
        row = {k: r[k] for k in ("size", "group", "known", "truth", "sha256")}
        row["file"] = os.path.relpath(path, out)
        for name in order:
            t0 = time.perf_counter()
            x = raw[name] = engines[name](batch, t)
            hits = decode_yolo_output(x, NAMES, t, 0.25, 0.45)
            times[name].append(1000 * (time.perf_counter() - t0))
            if not np.isfinite(x).all():
                raise ValueError("Nonfinite result")
            row[name] = [
                {k: h[k] for k in ("label", "bbox_xyxy", "confidence")} for h in hits
            ]
        if condition == "reference" and "v5" in r and row["v5"] != r["v5"]:
            raise ValueError(f"V5 predictions changed at {index}")
        row["same_raw"] = all(
            np.array_equal(raw["v5"][:, :5], x[:, :5]) for x in raw.values()
        )
        row["same_fuel"] = all(fuel(row[n]) == fuel(row["v5"]) for n in order)
        if not (row["same_raw"] and row["same_fuel"]):
            raise ValueError(f"FUEL or box regression at {index}")
        yield row, times
        order.append(order.pop(0))
        if index % 250 == 0:
            print("Paired frames", index + 1, flush=True)


def paired(rows, cls, names):
    totals = {k: Counter() for k in names}
    changes = {k: Counter() for k in names if k != "v5"}
    for r in rows:
        if cls not in r["known"]:
            continue
        gt = [d["bbox_xyxy"] for d in r["truth"] if d["label"] == cls]
        misses = {}
        for k in names:
            hits = [d for d in r[k] if d["label"] == cls]
            misses[k] = unmatched(gt, hits)
            c = counts(gt, hits, r["size"][::-1])
            c["matched75"] = len(gt) - len(unmatched(gt, hits, 0.75))
            totals[k].update(c)
        for k, delta in changes.items():
            delta.update(
                recovered=len(misses["v5"] - misses[k]),
                lost=len(misses[k] - misses["v5"]),
            )
    return {
        "models": {k: {**v, **ratios(v)} for k, v in totals.items()},
        "change": changes,
    }


def score(rows, names):
    groups = {r["group"] for r in rows}
    panels = replay_panels(groups)
    review = {
        k: v
        for k, v in panels.items()
        if k in ("expanded", "fourteen_matches", "post_calibration", "color_practice")
        and groups.intersection(v)
    }
    if groups.intersection(NEW):
        if not set(NEW) <= groups:
            raise ValueError("Missing 360 drive")
        review["panorama"] = NEW
    review.update({g: (g,) for g in sorted(groups)})
    return {
        k: {
            cls: paired([r for r in rows if r["group"] in g], cls, names)
            for cls in NAMES
            if any(r["group"] in g and cls in r["known"] for r in rows)
        }
        for k, g in review.items()
    }


def run(paths, out, items):
    out.mkdir(exist_ok=False, parents=True)
    cv2.setNumThreads(1)
    ids = {k: digest(p) for k, p in paths.items()}
    rows = []
    for r, times in replay(paths, items, out):
        rows.append(r)
    if not rows or ids != {k: digest(p) for k, p in paths.items()}:
        raise ValueError("Missing replay or changed models")
    frames = out / "frames.json"
    frames.write_text(json.dumps(rows, allow_nan=False))
    report = {
        "sha256": ids,
        "frames": len(rows),
        "frames_sha256": digest(frames),
        "reference": REF_HASH,
        "confidence": 0.25,
        "nms": 0.45,
        "iou": 0.50,
        "same_fuel": len(rows),
        "same_raw": len(rows),
        "desktop_ms": {
            k: np.percentile(v, [50, 95]).tolist() for k, v in times.items()
        },
        "panels": score(rows, paths),
    }
    (out / "scores.json").write_text(
        json.dumps(report, indent=2, allow_nan=False) + "\n"
    )
    for key in [
        "expanded",
        "fourteen_matches",
        "bare-base-v5",
        "practice-mixed-v5",
        "panorama",
    ]:
        if key in report["panels"]:
            print(
                key,
                {
                    k: (r["tp"], r["fp"], r.get("large_tp", 0))
                    for k, r in report["panels"][key]["robot"]["models"].items()
                },
            )


def stress(paths, *, output=RESULT, references=None):
    """Use the same artificial exposure and motion sensitivity check as the V5 replay."""
    cv2.setNumThreads(1)
    all_items = list(prior()) + list(new_views())
    groups = replay_panels({r["group"] for _, r in all_items})["expanded"]
    allowed = set(groups) | set(NEW) | {"bare-base-v5", "practice-mixed-v5"}
    items = [item for item in all_items if item[1]["group"] in allowed]
    if len(items) != 676:
        raise ValueError("Incomplete motion replay")
    ids = {k: digest(p) for k, p in paths.items()}
    if references is None:
        references = (RESULT, ROOT / "joint-v6-360")
    for dest in references:
        if ids != json.loads((dest / "scores.json").read_text())["sha256"]:
            raise ValueError("Changed comparison models")
    trials = {}
    for variant in ("brightness_60pct", "horizontal_3px", "horizontal_7px"):
        records = [r for r, _ in replay(paths, items, output, condition=variant)]
        panels = score(records, paths)
        trials[variant] = {
            k: panels[k]["robot"]
            for k in ("expanded", "panorama", "bare-base-v5", "practice-mixed-v5")
        }
        print(
            variant,
            {
                k: [(v["tp"], v["fp"]) for v in t["models"].values()]
                for k, t in trials[variant].items()
            },
        )
    if ids != {k: digest(p) for k, p in paths.items()}:
        raise ValueError("Models changed during replay")
    (output / "stress.json").write_text(
        json.dumps(
            {
                "sha256": ids,
                "identical_raw_and_fuel": len(trials) * len(items),
                "trials": trials,
            },
            indent=2,
            allow_nan=False,
        )
        + "\n"
    )


if __name__ == "__main__":
    paths = {
        "v5": OLD / "last.onnx",
        "v6": MODEL / "last.onnx",
    }

    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--panorama", action="store_true")
    mode.add_argument("--stress", action="store_true")
    args = parser.parse_args()
    if args.stress:
        stress(paths)
    elif args.panorama:
        run(paths, ROOT / "joint-v6-360", new_views())
    else:
        run(paths, RESULT, prior())
