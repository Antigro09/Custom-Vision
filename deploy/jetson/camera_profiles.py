"""Generate the local desktop modes without overwriting dashboard edits."""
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
                             split_round_blobs=True, max_detections=16)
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


def create(directory):
    directory = Path(directory)
    template = yaml.safe_load((directory / "jetson-brio.yaml").read_text())
    for mode, config in desktop_modes(template).items():
        path = directory / (mode + ".yaml")
        if not path.exists():
            text = yaml.safe_dump(config, sort_keys=False)
            with path.open("x") as file:
                file.write(text)


if __name__ == "__main__":
    create("config")
