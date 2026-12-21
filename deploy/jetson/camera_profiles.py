"""Generate the local desktop modes without overwriting dashboard edits."""
import argparse
from copy import deepcopy
from pathlib import Path

import yaml


def desktop_modes(template):
    """Derive local Brio modes and uncalibrated 1280-wide MJPEG profiles."""
    tag, obj = template["pipelines"]
    if (template["networktables"]["enabled"] or template["dashboard"]["host"] != "127.0.0.1"
            or tag["type"] != "apriltag" or obj["type"] != "object"
            or tag["camera"] != obj["camera"]):
        raise ValueError("Expected a local Brio bench profile with one shared camera")
    color = deepcopy(obj)
    color["settings"] = dict(backend="hsv", task="detect", label="fuel",
                             hsv_lower=[16, 90, 75], hsv_upper=[40, 255, 255],
                             min_area_px=70, morphology_kernel=3,
                             split_round_blobs=True, group_fuel=True)
    modes = {}
    for name, pipelines in (("both-trt", [tag, obj]), ("tags", [tag]), ("fuel-trt", [obj]),
                            ("both-color", [tag, color]), ("fuel-color", [color])):
        modes[name] = deepcopy(dict(template, parallel_pair=len(pipelines) == 2,
                                    pipelines=pipelines))
    for height in (720, 800):
        for kind, source in (("mono", "tags"), ("color", "both-trt")):
            profile = deepcopy(modes[source])
            for pipe in profile["pipelines"]:
                pipe["camera"].update(height=height, controls={})
                if kind == "mono":
                    pipe["camera"]["mjpeg_grayscale"] = True
                pipe["calibration"] = pipe["robot_to_camera"] = None
                if pipe["type"] == "apriltag":
                    pipe["settings"]["mode"] = "2d"
            modes[f"{kind}-{height}"] = profile
    return modes


def dual_mode(shared, second):
    """Keep only the first camera's measured intrinsics when splitting a bench profile."""
    desktop_modes(shared)  # Check the local-only contract and shared capture.
    if not isinstance(second, str) or not second.startswith("/dev/"):
        raise ValueError("Pass a V4L2 camera path, preferably /dev/v4l/by-id/...-video-index0")
    result = deepcopy(shared)
    tag, obj = result["pipelines"]
    first = tag["camera"]["source"]
    first = f"/dev/video{first}" if isinstance(first, int) else first
    if Path(first).resolve() == Path(second).resolve():
        raise ValueError("Use two different camera devices")
    result["parallel_pair"] = False
    obj["camera"] = dict(source=second, backend="v4l2", fourcc="MJPG", width=1280,
                         height=720, fps=30, v4l2_buffers=2,
                         controls={"auto_exposure": 3, "exposure_dynamic_framerate": 0})
    obj["calibration"] = obj["robot_to_camera"] = None
    obj.pop("geometry", None)
    obj.pop("pickup", None)
    obj["settings"]["group_fuel"] = True
    if (obj["settings"].get("backend") == "tensorrt" and obj["settings"].get("labels") == ["fuel"]
            and obj["settings"].get("output_format") == "yolov8_raw" and obj["settings"].get("task") == "detect"
            and obj["settings"].get("allowed_class_ids") is None):
        obj["settings"].setdefault("refine_small_fuel", True)
    obj["settings"].pop("max_detections", None)
    return result


def create(directory, second=None):
    directory = Path(directory)
    template = yaml.safe_load((directory / "jetson-brio.yaml").read_text())
    for mode, config in desktop_modes(template).items():
        path = directory / (mode + ".yaml")
        if not path.exists():
            text = yaml.safe_dump(config, sort_keys=False)
            with path.open("x") as file:
                file.write(text)

    if second:
        path = directory / "dual-trt.yaml"
        if not path.exists():
            shared = yaml.safe_load((directory / "both-trt.yaml").read_text())
            config = dual_mode(shared, second)
            with path.open("x") as file:
                yaml.safe_dump(config, file, sort_keys=False)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--second-camera", help="Set up a second 720p30 MJPEG camera for FUEL")
    create("config", cli.parse_args().second_camera)
