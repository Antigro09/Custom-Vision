#!/usr/bin/env python3
"""Score a trusted local robot checkpoint on CPU, optionally after training exits.

Use --validation-only for interim checkpoints. Test scoring requires a complete
16-epoch run and deliberately uses the last checkpoint, independent of GPU ranking.
"""

import argparse
import hashlib
import json
import logging
import math
import os
import subprocess
import sys
import time
from pathlib import Path

# Pin the manifests and exact annotation bytes used for this pilot.
PILOT = "661d5d145e7d838aafca08e3479b8d7a9b3135bbd4c1142a1dd720ccd75f0592"
MANUAL = "77c14adf9d30f9cadd24d945a9b20266b652503cdf6e35fd73a269ae0fa62a03"


def verify_labels(folder, manifest, expected):
    digest = hashlib.sha256((folder / manifest).read_bytes())
    for label in sorted((folder / "labels").rglob("*.txt")):
        digest.update(
            label.relative_to(folder).as_posix().encode()
            + b"\0"
            + label.read_bytes()
            + b"\0"
        )
    if digest.hexdigest() != expected:
        raise ValueError(f"changed labels or manifest in {folder}")


class NmsLimit(logging.Handler):
    def __init__(self):
        super().__init__(logging.WARNING)
        self.exceeded = False

    def emit(self, record):
        if "nms time limit" in record.getMessage().lower():
            self.exceeded = True


def wait(pid, timeout):
    if pid <= 0 or timeout <= 0:
        raise ValueError("positive PID and timeout required")
    deadline = time.monotonic() + timeout
    while True:
        try:
            os.kill(pid, 0)  # process existence only
        except ProcessLookupError:
            return
        if time.monotonic() >= deadline:
            raise TimeoutError("training process still running")
        time.sleep(10)


def check_epoch(epochs, validation_only):
    if not epochs or epochs != list(range(1, len(epochs) + 1)):
        raise ValueError("invalid training history")
    if not validation_only and len(epochs) != 16:
        raise ValueError("incomplete training, test set remains closed")


def measure(args):
    os.environ.update(
        YOLO_CONFIG_DIR=str(
            Path(__file__).resolve().parents[1] / ".cache" / "ultralytics"
        ),
        YOLO_AUTOINSTALL="false",
        YOLO_OFFLINE="true",
        OPENBLAS_NUM_THREADS="2",
        MKL_NUM_THREADS="2",
        OMP_NUM_THREADS="2",
    )
    import cv2
    import torch
    import ultralytics
    import yaml
    from audit_robot_pilot import audit
    from evaluate_robot_pilot import read_examples, score
    from ultralytics.utils import LOGGER

    if ultralytics.__version__ != "8.4.150":
        raise ValueError("use the pinned .venv-export environment")
    torch.set_num_threads(2)
    cv2.setNumThreads(1)
    weights = args.run / "weights" / "last.pt"
    if not weights.is_file():
        raise FileNotFoundError(weights)
    digest = hashlib.sha256(weights.read_bytes()).hexdigest()
    model = ultralytics.YOLO(str(weights.resolve()))
    if model.names != {0: "robot"} or model.task != "detect":
        raise ValueError("expected robot-only detector")
    epochs = model.ckpt["train_results"]["epoch"]
    check_epoch(epochs, args.validation_only)
    yaml_path = args.pilot / "robot.yaml"
    if yaml.safe_load(yaml_path.read_text()) != {
        "path": str(args.pilot.resolve()),
        "train": "images/train",
        "val": "images/val",
        "test": "images/test",
        "names": {0: "robot"},
    }:
        raise ValueError("unexpected dataset specification")
    verify_labels(args.pilot, "manifest.json", PILOT)
    if not args.validation_only:
        verify_labels(args.manual, "manifest.csv", MANUAL)
    audit(args.pilot)
    rows = json.loads((args.pilot / "manifest.json").read_text())
    report = {"epoch": len(epochs), "sha256": digest, "device": "cpu", "imgsz": 512}
    seen = []
    model.add_callback("on_val_end", lambda evaluator: seen.append(evaluator.seen))
    monitor = NmsLimit()
    LOGGER.addHandler(monitor)
    for split in ["val"] if args.validation_only else ["val", "test"]:
        subset = [r for r in rows if r["split"] == split]
        for batch in (4, 1):
            monitor.exceeded = False
            seen.clear()
            result = model.val(
                data=str(yaml_path.resolve()),
                device="cpu",
                imgsz=512,
                batch=batch,
                workers=0,
                split=split,
                plots=False,
                verbose=False,
                save_json=False,
                project=str(args.output.resolve()),
                name=f"{split}-b{batch}",
            )
            if not monitor.exceeded:
                break
        if monitor.exceeded:
            raise RuntimeError("incomplete scoring due to suppression timeout")
        boxes = int(result.nt_per_class.sum())
        if seen != [len(subset)] or boxes != sum(r["count"] for r in subset):
            raise ValueError("incomplete split")
        metrics = {k: float(v) for k, v in result.results_dict.items()}
        if not all(math.isfinite(v) for v in metrics.values()):
            raise ValueError("invalid detector metrics")
        report[split] = {
            "images": len(subset),
            "boxes": boxes,
            "batch": batch,
            "metrics": metrics,
        }
    if not args.validation_only:
        manual = score(read_examples(args.manual, rows), model)
        if monitor.exceeded:
            raise RuntimeError("incomplete manual diagnostic")
        (args.output / "manual-frames.json").write_text(
            json.dumps(manual.pop("by_frame"), indent=2)
        )
        report["manual"] = manual
    if hashlib.sha256(weights.read_bytes()).hexdigest() != digest:
        raise ValueError("checkpoint changed during evaluation")
    pending = args.output / "scores.pending"
    pending.write_text(json.dumps(report, indent=2) + "\n")
    pending.replace(args.output / "scores.json")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("run", "pilot", "manual", "output"):
        p.add_argument("--" + name, type=Path, required=True)
    p.add_argument("--wait-for-pid", type=int)
    p.add_argument("--wait-seconds", type=int, default=14400)
    p.add_argument("--validation-only", action="store_true")
    p.add_argument("--worker", action="store_true", help=argparse.SUPPRESS)
    args = p.parse_args()
    if args.worker:
        measure(args)
        return
    args.output.mkdir(exist_ok=False, parents=True)
    status = args.output / "status.txt"
    try:
        if args.wait_for_pid is not None:
            status.write_text(f"Waiting for local trainer PID {args.wait_for_pid}\n")
            wait(args.wait_for_pid, args.wait_seconds)
        status.write_text("Scoring on CPU\n")
        subprocess.run([sys.executable, *sys.argv, "--worker"], check=True, timeout=900)
        status.write_text("Completed. Read scores.json\n")
        print((args.output / "scores.json").read_text())
    except Exception as exc:
        status.write_text(f"Evaluation incomplete, inspect log. {exc}\n")
        raise


if __name__ == "__main__":
    main()
