"""Stage a private, checksummed Jetson evaluation kit. Never copy a developer environment."""
import argparse
import gzip
import hashlib
import json
from pathlib import Path
import re
import shutil
import tarfile
import tempfile

if __package__:
    from .parity import boxes
else:
    from parity import boxes

ROOT = Path(__file__).resolve().parents[2]
NAME = "1086-fuel-jetson"
MODEL = Path("models/fuel-512")


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def stage(out, model_dir=Path("models/fuel-512-full")):
    source_model = (ROOT / model_dir).relative_to(ROOT)
    def copy(relative, dest_name=None):
        src = ROOT/relative
        if not src.is_file() or src.is_symlink() or not src.resolve().is_relative_to(ROOT):
            raise ValueError(f"Expected a regular project file {relative}")
        dest = out/(dest_name or relative)
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(src, dest)
        dest.chmod(0o755 if src.suffix == ".sh" else 0o644)
        return dest

    for pattern in ("custom_vision/*.py", "custom_vision/static/*.html", "custom_vision/static/*.css",
                    "custom_vision/static/*.js"):
        for src in ROOT.glob(pattern):
            copy(src.relative_to(ROOT))
    for path in ("config/jetson-brio.yaml", "config/jetson-track.yaml", "config/jetson-track-trt.yaml", "config/jetson-stereo.yaml",
                 "native/tag_workers.c", "native/recover_tag36h11.h", "native/cpu_tag_pose.hpp", "native/pose_batch.cpp", "scripts/build_pose_batch.sh",
                 "native/mjpeg_decode.cpp", "scripts/build_mjpeg_decode.sh",
                 "native/fuel_decode.cpp", "scripts/build_fuel_decode.sh", "scripts/benchmark_clusters.py", "scripts/benchmark_fuel_groups.py",
                 "scripts/benchmark_fuel_checks.py",
                 "native/cuda_preprocess.cu", "native/APRILTAG_LICENSE.txt", "scripts/build_cuda_preprocess.sh", "scripts/build_pupil.sh", "scripts/optimize_pupil.py",
                 "scripts/jetson_gpu_floor.py", "scripts/build_engine.sh", "scripts/evaluate_fuel.py", "scripts/benchmark_objects.py", "scripts/benchmark_tags.py",
                 "scripts/screen_calibration.py", "tools/CameraTarget.swift", "tools/tag-board.html",
                 "deploy/jetson/camera_profiles.py", "deploy/jetson/device.sh", "deploy/jetson/README.md",
                 "deploy/jetson/parity.py"):
        copy(path)

    for launcher in ("install-desktop.sh", "launch.sh"):
        copy("deploy/jetson/" + launcher, launcher)

    trained = copy(source_model/"best.onnx", MODEL/"best.onnx")
    info = json.loads(copy(source_model/"best.json", MODEL/"best.json").read_text())
    size = info["input_size"]
    if (info["onnx_sha256"] != digest(trained) or info["labels"] != ["fuel"] or info["task"] != "detect"
            or size not in ([512, 320], [512, 512]) or info["output_format"] != "yolov8_raw"
            or info.get("branch") != "one_to_many_full"
            or list(info["outputs"].values()) != [[1, 5, 3360 if size[1] == 320 else 5376]]):
        raise ValueError("Re-export a full single-class 512-wide FUEL head without TopK")
    for profile in ("jetson-brio", "jetson-track-trt", "jetson-stereo"):
        path = out/"config"/(profile+".yaml")
        text = path.read_text()
        if text.count("input_size: [512, 320]") != 1:
            raise ValueError(f"Unexpected input configuration in {profile}")
        path.write_text(text.replace("input_size: [512, 320]", f"input_size: {size}"))
    info["model_path"] = "best.onnx"
    (out/MODEL/"best.json").write_text(json.dumps(info,indent=2)+"\n")
    report = json.loads(copy(source_model/"best.evaluation.json", MODEL/"best.evaluation.json").read_text())
    if report["model_sha256"] != info["onnx_sha256"] or report["threshold"] != .5:
        raise ValueError("Evaluate this model before bundling it")
    # Only the pinned, already-public validation partition is included for FP16 parity.
    # No team photos, raw recordings, PyTorch files or calibration are staged.
    path = Path("data/public-fuel")
    validation = copy(path/"val.txt").read_text().splitlines()
    for case in report["validation_cases"]:
        boxes(case)
    identifiers = [r["id"] for r in report["validation_cases"]]
    if identifiers != ["26","27","28","30","31","44","45","53","54"] or validation != [
            f"./images/val/{i}.jpg" for i in identifiers]:
        raise ValueError("Expected the original public validation subset")
    for name in identifiers:
        for sub,ext in (("images","jpg"),("labels","txt")):
            a = copy(path/sub/"val"/(name+"."+ext))
            if digest(a) != digest(ROOT/"data/augmented-fuel"/sub/"val"/a.name):
                raise ValueError("Validation data changed since augmentation")
    source = json.loads((ROOT/"data/project516/source.json").read_text())
    (out/"PUBLIC-SOURCES.json").write_text(json.dumps(
        {k:v for k,v in source.items() if k!="entries"},indent=2)+"\n")
    for d in ("data", "calibration"):
        (out/d).mkdir(exist_ok=True)
    manifest = []
    for file in sorted(out.rglob("*")):
        if file.is_file():
            relative = str(file.relative_to(out))
            if not re.fullmatch(r"[.a-zA-Z0-9_/-]+", relative):
                raise ValueError("Unexpected filename")
            if file.suffix in (".json",".yaml",".onnx") and b"/Users/" in file.read_bytes():
                raise ValueError("Local path in model or configuration")
            manifest.append(f"{digest(file)}  {relative}\n")
    (out/"SHA256SUMS").write_text("".join(manifest))


def package(output, model_dir=None):
    output.mkdir(parents=True,exist_ok=True)
    archive = output/(NAME+".tar.gz")
    with tempfile.TemporaryDirectory(dir=output) as directory:
        folder = Path(directory)/NAME
        folder.mkdir()
        if model_dir is None:
            stage(folder)
        else:
            stage(folder, model_dir)
        # Normalize the outer gzip header as well as the tar member times.
        with (folder.with_suffix(".tar.gz").open("wb") as dest,
              gzip.GzipFile(filename="", fileobj=dest, mode="wb", compresslevel=4, mtime=0) as stream,
              tarfile.open(fileobj=stream, mode="w") as tar):
            for path in sorted(folder.rglob("*")):
                entry = tar.gettarinfo(str(path), str(path.relative_to(folder.parent)))
                entry.uname = entry.gname = ""
                entry.uid = entry.gid = entry.mtime = 0
                entry.mode = 0o755 if path.is_dir() or path.suffix == ".sh" else 0o644
                if path.is_dir():
                    tar.addfile(entry)
                else:
                    with path.open("rb") as f:
                        tar.addfile(entry,f)
        folder.with_suffix(".tar.gz").replace(archive)
    sha = digest(archive)
    archive.with_suffix(".gz.sha256").write_text(f"{sha}  {archive.name}\n")
    print(archive, sha)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--output",type=Path,default=ROOT/"build/jetson")
    cli.add_argument("--model-dir", type=Path, help="Full evaluated export directory within this project")
    args = cli.parse_args()
    package(args.output, args.model_dir)
