"""Create a separate private Kitbot SD file from the public v2 disk. No device I/O."""

import argparse
import hashlib
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

import yaml

from deploy.images.prepare import FINAL_SHA, sha
from scripts.stage_v8 import PIN, stage

ROOT = Path(__file__).resolve().parents[3]
SIZE = 24086839296
START, END = 1493 << 20, 22961 << 20
SERVICE = "etc/systemd/system/world-model.service"
OUTPUT = "1086-objects-orin-nano-v8-shadow.img"


def run(*args, cwd=None, commands=None):
    result = subprocess.run(
        args, cwd=cwd, input=commands, capture_output=True, text=True, check=True
    )
    if args[0] == "debugfs":
        errors = [
            s for s in result.stderr.splitlines() if s and not s.startswith("debugfs ")
        ]
        if errors:
            raise ValueError(errors[:6])
    return result.stdout


def check_manifest(folder):
    if folder.is_symlink() or any(p.is_symlink() for p in folder.rglob("*")):
        raise ValueError("Expected regular runtime files")
    actual = {
        str(p.relative_to(folder)): sha(p)
        for p in folder.rglob("*")
        if p.is_file() and p != folder / "SHA256SUMS"
    }
    expected = {
        name: digest
        for digest, name in (
            line.split("  ", 1)
            for line in (folder / "SHA256SUMS").read_text().splitlines()
        )
    }
    if (
        expected != actual
        or not {"start", "libforecast.so", "model/weights.f32"} <= actual.keys()
    ):
        raise ValueError("Invalid private motion runtime")


def install_paired_start(dst):
    """Add the optional CPU hint after provisioning. Retain the camera PID."""
    (dst / "bin").mkdir(exist_ok=True)
    launcher = dst / "bin/start"
    manifest = dst / "SHA256SUMS"
    sums = dict(
        (name, digest)
        for digest, name in (
            line.split("  ", 1) for line in manifest.read_text().splitlines()
        )
    )
    text = launcher.read_text()
    marker = "exec /usr/bin/python3 -m custom_vision.app"
    if sums.get("bin/start") != sha(launcher) or text.count(marker) != 1:
        raise ValueError("Unrecognized camera startup script")
    shutil.copyfile(ROOT / "deploy/jetson/paired-start", dst / "paired-start")
    launcher.write_text(text.replace(marker, ". /opt/vision/paired-start\n" + marker))
    sums["bin/start"] = sha(launcher)
    sums["paired-start"] = sha(dst / "paired-start")
    manifest.write_text("".join(f"{sums[name]}  {name}\n" for name in sorted(sums)))


def overlay(temp, runtime, weights):
    """Staging is private and outside the release folder."""
    world = runtime / "opt/1086-world"
    check_manifest(world)
    if (runtime / SERVICE).is_symlink() or "User=cv1086\n" not in (
        runtime / SERVICE
    ).read_text():
        raise ValueError("Require the cv1086 SD service profile")
    app = temp / "app"
    dest = temp / "tree"
    dst = dest / "opt/vision"
    shutil.copytree(world, dest / "opt/1086-world")
    (dest / SERVICE).parent.mkdir(parents=True)
    shutil.copyfile(runtime / SERVICE, dest / SERVICE)
    stage(weights, dst / "models/bench-v8")
    (dst / "models/bench-v8/bench-settings.json").unlink()
    (dst / "config").mkdir()
    cfg = yaml.safe_load((ROOT / "config/v8-kitbot.yaml").read_text())
    p = cfg["pipelines"][0]
    p["settings"]["model_path"] = "/var/lib/custom-vision/v8-fp16.engine"
    if p["camera"]["controls"] or p["calibration"] or p["robot_to_camera"]:
        raise ValueError("Never include personal calibration in a disk template")
    (dst / "config/factory.yaml").write_text(yaml.safe_dump(cfg, sort_keys=False))
    run(
        "debugfs",
        "-R",
        "dump /opt/vision/scripts/build_engine.sh builder",
        app,
        cwd=temp,
    )
    (dst / "v8-inputs.sha256").write_text(
        f"{PIN}  models/bench-v8/v8.onnx\n"
        f"{sha(dst / 'models/bench-v8/v8.json')}  models/bench-v8/v8.json\n"
        f"{sha(temp / 'builder')}  scripts/build_engine.sh\n"
    )
    (dst / "bin").mkdir()
    for file in ("bin/start", "SHA256SUMS"):
        run(
            "debugfs",
            "-R",
            f"dump /opt/vision/{file} tree/opt/vision/{file}",
            app,
            cwd=temp,
        )
    install_paired_start(dst)
    existing = {
        "etc",
        "etc/systemd",
        "etc/systemd/system",
        "opt",
        "opt/vision",
        "opt/vision/models",
        "opt/vision/config",
        "opt/vision/bin",
    }
    lines = [
        "rm /opt/vision/config/factory.yaml",
        "rm /opt/vision/bin/start",
        "rm /opt/vision/SHA256SUMS",
    ]
    for item in sorted(dest.rglob("*")):
        name = str(item.relative_to(dest))
        if name in existing:
            continue
        if not re.fullmatch(r"[A-Za-z0-9_@/+,.:()=~% -]+", name) or item.is_symlink():
            raise ValueError(name)
        if item.is_dir():
            lines.append(f'mkdir "/{name}"')
        else:
            lines.append(f'write "tree/{name}" "/{name}"')
        mode = (
            "040755"
            if item.is_dir()
            else (
                "0100755"
                if name in ("opt/1086-world/start", "opt/vision/bin/start")
                else "0100644"
            )
        )
        lines.append(f'set_inode_field "/{name}" mode {mode}')
    link = "/etc/systemd/system/multi-user.target.wants/world-model.service"
    lines.append(f"symlink {link} /{SERVICE}")
    run("debugfs", "-w", "-f", "-", app, cwd=temp, commands="\n".join(lines) + "\n")
    run("e2fsck", "-fn", app)
    if f'"/{SERVICE}"' not in run("debugfs", "-R", "stat " + link, app):
        raise ValueError("World model boot link missing")
    readback = temp / "readback"
    readback.mkdir()
    # A plain dump verifies the image without asking the host to assign Linux
    # owners to extracted files. Recursive rdump needs root on macOS.
    checks = []
    for item in sorted(world.rglob("*")):
        name = item.relative_to(world)
        target = readback / "1086-world" / name
        if item.is_dir():
            target.mkdir(parents=True, exist_ok=True)
        else:
            target.parent.mkdir(parents=True, exist_ok=True)
            checks.append(f'dump "/opt/1086-world/{name}" "readback/1086-world/{name}"')
    run("debugfs", "-f", "-", app, cwd=temp, commands="\n".join(checks) + "\n")
    check_manifest(readback / "1086-world")
    if sha(world / "SHA256SUMS") != sha(readback / "1086-world/SHA256SUMS"):
        raise ValueError("World runtime changed")
    for f in [dest / SERVICE, *dst.rglob("*")]:
        if f.is_file():
            run(
                "debugfs",
                "-R",
                "dump /" + str(f.relative_to(dest)) + " probe",
                app,
                cwd=temp,
            )
            if sha(f) != sha(temp / "probe"):
                raise ValueError("Readback failed for " + str(f))
            (temp / "probe").unlink()


def build(base, runtime, weights, output):
    if base.is_symlink() or not base.is_file() or base.stat().st_size != SIZE:
        raise ValueError("Expected the prepared public v2 regular disk image")
    final = output / OUTPUT
    sums = output / (OUTPUT + ".sha256")
    if any(f.exists() or f.is_symlink() for f in (final, sums)):
        raise FileExistsError(final)
    with tempfile.TemporaryDirectory(dir=output) as work:
        temp = Path(work).resolve()
        original = hashlib.sha256()
        chunks = ["before", "app", "after"]
        with base.open("rb") as src:
            for name, length in zip(chunks, [START, END - START, SIZE - END]):
                with (temp / name).open("xb") as f:
                    while length:
                        b = src.read(min(length, 4 << 20))
                        if not b:
                            raise ValueError("Truncated base")
                        f.write(b)
                        original.update(b)
                        length -= len(b)
        if original.hexdigest() != FINAL_SHA:
            raise ValueError("Wrong public base")
        overlay(temp, runtime, weights)
        print("Private filesystem verified", flush=True)
        disk = temp / "assembled.img"
        digest = hashlib.sha256()
        with disk.open("xb") as dst:
            for name in chunks:
                with (temp / name).open("rb") as src:
                    for b in iter(lambda: src.read(4 << 20), b""):
                        dst.write(b)
                        digest.update(b)
        if disk.stat().st_size != SIZE or sha(disk) != digest.hexdigest():
            raise ValueError("Bad disk readback")
        os.link(disk, final)
        with sums.open("x") as f:
            f.write(digest.hexdigest() + "  " + final.name + "\n")
        print(final, digest.hexdigest())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("base", type=Path)
    parser.add_argument("runtime", type=Path)
    parser.add_argument(
        "--weights", type=Path, default=ROOT / "models/bench-v8/v8.onnx"
    )
    args = parser.parse_args()
    os.umask(0o077)
    build(args.base, args.runtime, args.weights, args.base.parent)
