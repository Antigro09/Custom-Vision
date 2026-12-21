"""Make clean local profiles. No camera IDs, calibration or team network connection."""
from pathlib import Path
import copy
import yaml
from deploy.jetson.camera_profiles import desktop_modes

root = Path("config")
profiles = desktop_modes(yaml.safe_load((root/"jetson-brio.yaml").read_text()))
for name, cfg in profiles.items():
    for p in cfg["pipelines"]:
        p["camera"]["controls"] = {}
        if p["type"] == "apriltag":
            p["settings"]["batch_pose"] = False
        elif p["settings"]["backend"] == "tensorrt":
            p["settings"].update(model_path="/var/lib/custom-vision/best.engine",
                                 refine_small_fuel=True, group_fuel=True)
            p["camera"]["native_mjpeg"] = True
    if len(cfg["pipelines"]) == 2:
        cfg["pipelines"][0]["camera"] = copy.deepcopy(cfg["pipelines"][1]["camera"])
    (root/(name+".yaml")).write_text(yaml.safe_dump(cfg, sort_keys=False))
factory = copy.deepcopy(profiles["fuel-trt"])
factory["device_role"] = "jetson_objects"
factory["networktables"]["enabled"] = True
factory["dashboard"]["stream_fps"] = 8
(root/"factory.yaml").write_text(yaml.safe_dump(factory, sort_keys=False))
