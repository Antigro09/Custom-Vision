"""Stage an isolated V8 bench model. Never modify live settings, NT or camera services."""

import argparse
import hashlib
import json
import shutil
import subprocess
from pathlib import Path

PIN = "e5ee67549d209a8d3d56cba9e8e3ec854b4f4e2e96d90620c586baeb762ceb86"


def sha(p):
    # JetPack 6 ships Python 3.10, before hashlib.file_digest.
    h = hashlib.sha256()
    with p.open("rb") as f:
        for block in iter(lambda: f.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


def write(path, obj):
    with path.open("x") as f:
        json.dump(obj, f, indent=2)


def stage(source, dest, *, tensorrt=False):
    metadata = json.loads(source.with_suffix(".json").read_text())
    if (
        sha(source) != PIN
        or metadata["onnx_sha256"] != PIN
        or metadata["labels"] != ["fuel", "robot"]
        or metadata["input_size"] != [512, 512]
        or metadata["output_format"] != "yolov8_raw"
        or metadata["task"] != "detect"
        or metadata["outputs"] != {"output0": [1, 6, 5376]}
    ):
        raise ValueError("Incorrect V8 model or companion JSON")
    dest.mkdir(exist_ok=False, parents=True)
    model = dest / "v8.onnx"
    shutil.copyfile(source, model)
    if sha(model) != PIN:
        raise ValueError("Copy changed")
    write(model.with_suffix(".json"), dict(metadata, model_path=model.name))
    if tensorrt:
        engine = dest / "v8-fp16.engine"
        subprocess.run(
            [
                "bash",
                str(Path(__file__).with_name("build_engine.sh")),
                str(model),
                str(engine),
            ],
            check=True,
        )
        if not engine.stat().st_size or sha(model) != PIN:
            raise ValueError("Incomplete engine")
        write(
            engine.with_suffix(".json"),
            dict(metadata, model_path=engine.name, engine_sha256=sha(engine)),
        )
        model = engine
    settings = {
        "backend": "tensorrt" if tensorrt else "opencv_onnx",
        "model_path": str(model.resolve()),
        "labels": ["fuel", "robot"],
        "input_size": [512, 512],
        "task": "detect",
        "output_format": "yolov8_raw",
        "temporal_robots": True,
        "confidence_threshold": 0.25,
        "iou_threshold": 0.45,
        "group_fuel": False,
        "refine_small_fuel": False,
    }
    write(dest / "bench-settings.json", settings)
    return settings


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("model", type=Path)
    p.add_argument("destination", type=Path)
    p.add_argument(
        "--tensorrt", action="store_true", help="Build locally on the target Jetson"
    )
    args = p.parse_args()
    print(stage(args.model, args.destination, tensorrt=args.tensorrt))
