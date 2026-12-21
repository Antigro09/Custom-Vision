import shutil
from pathlib import Path

import pytest
import yaml

from custom_vision.config import load_config
from deploy.jetson.camera_profiles import create, desktop_modes


def test_desktop_preserves_local_edits_and_shares_one_camera(tmp_path):
    shutil.copy("config/jetson-brio.yaml", tmp_path)
    create(tmp_path)
    for name in ("both-trt", "both-color", "tags", "fuel-trt", "fuel-color"):
        path = tmp_path / (name + ".yaml")
        cfg = load_config(path)
        assert cfg["networktables"]["enabled"] is False
        assert cfg["dashboard"]["host"] == "127.0.0.1"
        assert cfg["parallel_pair"] == name.startswith("both-")
        pipes = cfg["pipelines"]
        assert len(pipes) == (2 if name.startswith("both-") else 1)
        assert all(p["camera"] == pipes[0]["camera"] for p in pipes)
        assert all(p["camera"]["v4l2_buffers"] == 2 for p in pipes)
        if name != "tags":
            assert pipes[-1]["settings"]["backend"] == ("tensorrt" if name.endswith("-trt") else "hsv")
    local = tmp_path / "both-trt.yaml"
    local.write_text("# previously saved settings\n")
    create(tmp_path)
    assert local.read_text() == "# previously saved settings\n"


def test_desktop_rejects_nonbench_template():
    source = yaml.safe_load(Path("config/jetson-brio.yaml").read_text())
    source["networktables"]["enabled"] = True
    with pytest.raises(ValueError, match="local Brio"):
        desktop_modes(source)


@pytest.mark.parametrize("height", [720, 800])
@pytest.mark.parametrize("kind", ["mono", "color"])
def test_generic_mjpeg_modes_are_uncalibrated_and_keep_od_color_only(tmp_path, height, kind):
    shutil.copy("config/jetson-brio.yaml", tmp_path)
    create(tmp_path)
    config = load_config(tmp_path / f"{kind}-{height}.yaml")
    assert not config["networktables"]["enabled"]
    pipes = config["pipelines"]
    assert [p["type"] for p in pipes] == (["apriltag"] if kind == "mono" else ["apriltag", "object"])
    for p in pipes:
        cam = p["camera"]
        assert (cam["width"], cam["height"]) == (1280, height)
        assert not cam.get("controls") and not p["calibration"]
        assert cam.get("mjpeg_grayscale", False) is (kind == "mono")
    assert pipes[0]["settings"]["mode"] == "2d"


def test_two_cameras_keep_their_own_settings_and_saved_edits(tmp_path):
    shutil.copy("config/jetson-brio.yaml", tmp_path)
    create(tmp_path)
    source = tmp_path / "both-trt.yaml"
    shared = yaml.safe_load(source.read_text())
    for pipe in shared["pipelines"]:
        pipe["camera"]["controls"] = {"auto_exposure": 1, "exposure_time_absolute": 24}
        pipe["calibration"] = "measured-front.json"
    shared["pipelines"][0]["settings"]["mode"] = "3d"
    source.write_text(yaml.safe_dump(shared))
    with pytest.raises(ValueError, match="two different"):
        create(tmp_path, second="/dev/video0")
    create(tmp_path, second="/dev/video2")
    path = tmp_path / "dual-trt.yaml"
    dual = yaml.safe_load(path.read_text())
    tags, objects = dual["pipelines"]
    assert not dual["parallel_pair"] and not dual["networktables"]["enabled"]
    assert tags == shared["pipelines"][0]
    assert objects["camera"]["source"] == "/dev/video2"
    assert objects["camera"]["controls"] == {"auto_exposure": 3, "exposure_dynamic_framerate": 0}
    assert objects["calibration"] is objects["robot_to_camera"] is None
    assert objects["settings"]["group_fuel"] and objects["settings"]["input_size"] == [512, 320]
    assert objects["settings"]["refine_small_fuel"] is True
    assert not ({"geometry", "pickup"} & objects.keys())
    objects["camera"]["controls"] = {"auto_exposure": 1, "exposure_time_absolute": 55}
    path.write_text(yaml.safe_dump(dual))
    create(tmp_path, second="/dev/video4")
    assert yaml.safe_load(path.read_text()) == dual
    assert yaml.safe_load(source.read_text()) == shared
