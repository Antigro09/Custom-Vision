"""Run the SD launcher in a temporary tree with a stand-in engine writer."""

import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

import pytest
import yaml

from custom_vision.config import load_config
from deploy.images import prepare, usb
from deploy.jetson.sd.private_image import check_manifest

ROOT = Path(__file__).resolve().parents[1]


def digest(f):
    return hashlib.sha256(f.read_bytes()).hexdigest()


def test_brio_boot_preserves_detector_and_keeps_metric_outputs_off():
    profile = load_config(ROOT / "config/v8-kitbot.yaml")
    original = load_config(ROOT / "config/v8-brio-bench.yaml")
    assert profile["pipelines"] == original["pipelines"]
    assert profile["networktables"] == dict(
        enabled=True,
        team=1086,
        table="/CustomVision/jetson-objects",
        period_ms=10,
        java_stream=True,
    )
    assert not original["networktables"]["enabled"]
    assert profile["dashboard"]["host"] == "127.0.0.1"
    p = profile["pipelines"][0]
    assert p["name"] == "intake_objects"
    assert not p["calibration"] and not p.get("pickup") and not p["robot_to_camera"]
    assert p["settings"]["labels"] == ["fuel", "robot"]


def test_image_pins_and_legacy_usb():
    integrity = {
        name: pin
        for pin, name in (
            line.split()
            for line in (ROOT / "deploy/images/SHA256SUMS").read_text().splitlines()
        )
    }
    assert integrity["prepare.py"] == digest(ROOT / "deploy/images/prepare.py")
    assert integrity[prepare.JET + ".delta"] == prepare.PATCH_SHA
    assert integrity[prepare.PI + ".xz"] == prepare.PI_SHA
    assert prepare.JET_RELEASE.endswith("/vision-sd-v2/")
    assert prepare.PI_RELEASE.endswith("/vision-sd-v1/")
    assert usb.JETSON_V1 != prepare.FINAL_SHA


def test_private_model_package_refuses_extra_files_and_symlinks(tmp_path):
    (tmp_path / "model").mkdir()
    files = [tmp_path / n for n in ("start", "libforecast.so", "model/weights.f32")]
    for f in files:
        f.write_text("fixture")
    (tmp_path / "SHA256SUMS").write_text(
        "".join(f"{digest(f)}  {f.relative_to(tmp_path)}\n" for f in files)
    )
    check_manifest(tmp_path)
    extra = tmp_path / "unexpected"
    extra.write_text("extra")
    with pytest.raises(ValueError):
        check_manifest(tmp_path)
    extra.unlink()
    extra.symlink_to(tmp_path / "start")
    with pytest.raises(ValueError):
        check_manifest(tmp_path)


@pytest.mark.skipif(
    sys.platform == "win32" or not shutil.which("sha256sum"), reason="Unix launcher"
)
@pytest.mark.parametrize("joint", [False, True])
def test_managed_engine_cache_rebuild_and_failure(tmp_path, joint):
    root = tmp_path / "app"
    state = tmp_path / "state"
    profile = "v8-fp16" if joint else "best"
    digestfile = "v8-inputs.sha256" if joint else "engine-inputs.sha256"
    model = root / ("models/bench-v8/v8.onnx" if joint else "models/fuel-512/best.onnx")
    model.parent.mkdir(parents=True)
    model.write_bytes(b"fake ONNX")
    model.with_suffix(".json").write_text(json.dumps(dict(labels=["fuel", "robot"])))
    for name in ("bin", "config", "scripts"):
        (root / name).mkdir()
    config = {
        "pipelines": [{"settings": {"model_path": str(state / (profile + ".engine"))}}]
    }
    (root / "config/factory.yaml").write_text(yaml.safe_dump(config))
    (root / "device").write_text("L4T test")
    (root / "builder").write_text("builder test")
    build = root / "scripts/build_engine.sh"
    build.write_text('set -e\necho request >> attempts\ntest ! -e fail\ncp "$1" "$2"\n')
    (root / digestfile).write_text(
        "".join(f"{digest(f)}  {f.relative_to(root)}\n" for f in [model, build])
    )
    launcher = (ROOT / "deploy/jetson/sd/start").read_text()
    launcher = launcher.replace("/opt/vision", str(root)).replace(
        "/var/lib/custom-vision", str(state)
    )
    launcher = launcher.replace("/etc/nv_tegra_release", "device").replace(
        "/usr/src/tensorrt/bin/trtexec", "builder"
    )
    marker = "exec /usr/bin/python3 -m custom_vision.app"
    assert marker in launcher
    start = root / "bin/start"
    start.write_text(launcher.split(marker)[0] + "echo launched\n")

    def launch(level=2, ok=True):
        env = dict(
            os.environ,
            VISION_TRT_BUILDER_LEVEL=str(level),
            PATH=str(Path(sys.executable).parent) + os.pathsep + os.environ["PATH"],
        )
        run = subprocess.run(
            ["bash", str(start)], env=env, capture_output=True, text=True
        )
        assert (run.returncode == 0) == ok, run.stderr
        assert ("launched" in run.stdout) == ok

    def attempts():
        return len((root / "attempts").read_text().splitlines())

    launch()
    launch()
    engine = state / (profile + ".engine")
    assert attempts() == 1 and engine.read_bytes() == model.read_bytes()
    if joint:
        metadata = engine.with_suffix(".json")
        assert json.loads(metadata.read_text())["engine_sha256"] == digest(engine)
        metadata.unlink()
    else:
        engine.write_bytes(b"corrupt")
    launch()
    assert attempts() == 2
    (root / "fail").touch()
    launch(level=3, ok=False)
    assert attempts() == 3 and engine.read_bytes() == model.read_bytes()
    (root / "fail").unlink()
    model.write_bytes(b"changed ONNX")
    launch(level=3, ok=False)
    assert attempts() == 3
    (state / "config/local.yaml").write_text("pipelines: []\n")
    launch()
    assert attempts() == 3


@pytest.mark.parametrize("cores,allowed", [(4, True), (6, False), (6, True)])
def test_cpu_split_is_optional_and_preserves_app_arguments(tmp_path, cores, allowed):
    launcher = ROOT / "deploy/jetson/paired-start"
    for name, code in {
        "nproc": f"echo {cores}",
        "taskset": f'echo "$@" >>trace; exit {int(not allowed)}',
        "uclampset": 'echo "$@" >>trace',
    }.items():
        f = tmp_path / name
        f.write_text("#!/bin/sh\n" + code + "\n")
        f.chmod(0o755)
    env = dict(os.environ, PATH=str(tmp_path) + os.pathsep + os.environ["PATH"])
    result = subprocess.run(
        ["bash", str(launcher), "printf", "%s", "arg with spaces"],
        env=env,
        cwd=tmp_path,
        capture_output=True,
        text=True,
        check=True,
    )
    assert result.stdout.endswith("arg with spaces")
    trace = tmp_path / "trace"
    if cores != 6:
        assert not trace.exists()
    else:
        assert "-pc 0-3 " in trace.read_text()
        assert ("-m 768 -p " in trace.read_text()) == allowed


def test_paired_sd_script_is_checked_and_preserves_final_exec(tmp_path):
    from deploy.jetson.sd.private_image import install_paired_start

    (tmp_path / "bin").mkdir()
    start = tmp_path / "bin/start"
    shutil.copyfile(ROOT / "deploy/jetson/sd/start", start)
    manifest = tmp_path / "SHA256SUMS"
    manifest.write_text(f"{digest(start)}  bin/start\n")
    install_paired_start(tmp_path)
    assert (
        ". /opt/vision/paired-start\nexec /usr/bin/python3 -m custom_vision.app"
        in start.read_text()
    )
    launcher = tmp_path / "paired-start"
    assert f"{digest(launcher)}  paired-start" in manifest.read_text()
    assert f"{digest(start)}  bin/start" in manifest.read_text()
    subprocess.run(["bash", "-n", start], check=True)
    run = subprocess.run(
        ["bash", "-c", '. "$1"; echo ready', "test", str(launcher)],
        check=True,
        text=True,
        capture_output=True,
    )
    assert run.stdout.endswith("ready\n")
    start.write_text("unexpected")
    with pytest.raises(ValueError, match="startup"):
        install_paired_start(tmp_path)
