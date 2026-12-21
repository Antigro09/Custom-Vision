"""Fine-tune a single two-class YOLO26n with per-frame label coverage."""

import argparse
import os
from pathlib import Path

if __package__:
    from .joint_data import NAMES, coverage
else:
    from joint_data import NAMES, coverage

ROOT = Path(__file__).resolve().parents[1]


def set_supervision(criterion, files, device):
    """Mask unknown negatives in BOTH training heads without changing their box losses."""
    import torch

    mask = torch.tensor(
        [coverage(f) for f in files], device=device, dtype=torch.float32
    )[:, None, :]
    for loss in (criterion.one2many, criterion.one2one):
        if loss.nc != 2 or loss.bce.reduction != "none":
            raise ValueError("Unexpected YOLO loss contract")
        loss.bce.weight = mask


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, required=True)
    parser.add_argument("--weights", type=Path, required=True)
    parser.add_argument("--epochs", type=int, default=12)
    parser.add_argument("--batch", type=int, default=16)
    parser.add_argument("--device", default="mps")
    parser.add_argument("--name", default="joint-v1")
    parser.add_argument(
        "--replay", action="store_true", help="Low-rate fine-tuning from joint weights"
    )
    a = parser.parse_args()
    if not a.data.is_file() or not a.weights.is_file() or min(a.epochs, a.batch) < 1:
        parser.error(
            "Use local data, a trusted checkpoint and positive epochs and batch"
        )
    os.environ.update(
        YOLO_CONFIG_DIR=str(ROOT / ".cache/ultralytics"),
        YOLO_AUTOINSTALL="false",
        YOLO_OFFLINE="true",
    )
    import cv2
    import torch
    import ultralytics
    from ultralytics.models.yolo.detect import DetectionTrainer

    if ultralytics.__version__ != "8.4.150":
        parser.error("Use pinned .venv-export")
    ultralytics.settings.update({"sync": False})
    torch.set_num_threads(4)
    cv2.setNumThreads(1)

    class JointTrainer(DetectionTrainer):
        def preprocess_batch(self, batch):
            batch = super().preprocess_batch(batch)
            if list(self.data["names"].values()) != NAMES or any(
                getattr(self.args, k)
                for k in ("mosaic", "mixup", "cutmix", "copy_paste")
            ):
                raise ValueError(
                    "Expected ordered fuel, robot and no cross-image augmentation"
                )
            if getattr(self.model, "criterion", None) is None:
                self.model.criterion = self.model.init_criterion()
            set_supervision(self.model.criterion, batch["im_file"], self.device)
            return batch

    model = ultralytics.YOLO(str(a.weights.resolve()))
    if model.task != "detect" or list(model.names.values()) not in (["robot"], NAMES):
        parser.error("Start with a trusted robot or joint detector")
    if a.replay and list(model.names.values()) != NAMES:
        parser.error("Replay requires joint weights")
    lr = 0.00035 if a.replay else 0.001
    # Single-device only. Keep im_file aligned with every pixel contributing to the loss.
    model.train(
        trainer=JointTrainer,
        data=str(a.data.resolve()),
        epochs=a.epochs,
        batch=a.batch,
        imgsz=512,
        device=a.device,
        workers=0,
        project=str(ROOT / "data/training"),
        name=a.name,
        exist_ok=False,
        seed=1086,
        plots=False,
        amp=False,
        mosaic=0.0,
        mixup=0.0,
        cutmix=0.0,
        copy_paste=0.0,
        close_mosaic=0,
        optimizer="AdamW",
        lr0=lr,
        freeze=4 if a.replay else None,
        lrf=0.1,
        warmup_epochs=1.0,
        warmup_bias_lr=lr,
        val=False,
        cache=False,
        cls_remap=True,
    )


if __name__ == "__main__":
    main()
