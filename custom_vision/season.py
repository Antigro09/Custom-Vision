"""Print copyable Java for the loaded camera config. No networking or hardware access."""
import argparse
import json
from pathlib import Path

from .config import load_config
from .practice import binding, signature
from .revisions import geometry_revisions


def java(config, *, class_file=False):
    nt = config["networktables"]
    root = nt.get("table", "/CustomVision")
    lines = []
    cameras = []
    access = "public" if class_file else "private"
    if not nt.get("enabled") or not nt.get("java_stream"):
        lines.append("// Enable networktables.enabled and networktables.java_stream on the coprocessor.")
    refs, used, pins = [], set(), []
    layout = None
    for i, cfg in enumerate(config["pipelines"]):
        if not cfg["enabled"]:
            continue
        tag = cfg["type"] == "apriltag"
        rev = geometry_revisions(cfg, config)
        pin = binding(cfg, rev)
        camera = cfg["camera"]
        source = camera["source"]
        if isinstance(source, int):
            source = f"/dev/video{source}"
        identity = str(Path(source).resolve()) if str(source).startswith("/dev/") else str(source)
        calibrated = (cfg.get("calibration_data") or {})
        valid_size = (calibrated.get("width"), calibrated.get("height")) == (
            camera["width"], camera["height"])
        if tag and (cfg["settings"].get("mode") == "2d" or not valid_size or identity in used):
            pin = 0
        if "REPLACE_" in str(source) or not camera["capture_correction_verified"] or (
                camera["capture_correction_uncertainty_ms"] is None
                or camera["capture_correction_uncertainty_ms"] > 10):
            pin = 0
        if not pin:
            requirement = "tag layout" if tag else "metric stereo settings"
            lines.append(f"// Observation only. Check device, calibration, mount, timing and {requirement}.")
        # Names are distinct between boards, even for two snippet exports.
        default = ("tagCamera" if tag else "objectCamera") + str(i)
        familiar = {"front_tags": "frontTags", "left_tags": "leftTags",
                    "right_tags": "rightTags", "rear_tags": "rearTags"} if tag else {
                    "intake_objects": "intakeObjects"}
        variable = familiar.get(cfg["name"], default)
        cameras.append(variable)
        table = "/CustomVision/home-orange-pi-tags" if tag else "/CustomVision/jetson-objects"
        factory = "tags" if tag else "objects"
        if root == table:
            args = json.dumps(cfg["name"]) + (f", {pin}L" if pin else "")
            expr = f"CustomCamera.{factory}({args})"
        else:
            expr = ("new CustomCamera(edu.wpi.first.networktables.NetworkTableInstance.getDefault(), "
                    f"{json.dumps(root)}, {json.dumps(cfg['name'])}, CustomCamera.Kind.{factory.upper()}, {pin}L)")
        lines.append(f"{access} final CustomCamera {variable} = {expr};")
        if pin and tag:
            used.add(identity)
            layout = signature(rev["field_layout_revision"])
            refs.append(variable)
            pins.append((cfg['name'],pin))
        elif pin and cfg.get("pickup", {}).get("visual_odometry"):
            lines.append(f"// new StereoOdometry({variable}, measuredStartPose) after a stationary reset.")
    if 1 <= len(refs) <= 4:
        lines.append(f"{access} final VisionRig rig = new VisionRig({layout}L, {', '.join(refs)});")
        lines.append("// After odometry.update(...), call rig.update(odometry) once per loop.")
        if root == "/CustomVision/home-orange-pi-tags":
            lines.append("// Kitbot practice.properties, only with a measured practice layout")
            lines.append(f"// rigLayout={layout}")
            for n,(name,pin) in enumerate(pins,1):
                lines.append(f"// rigCamera{n}={name},{pin}")
    elif refs:
        lines.append("// Select at most four independent cameras per rig.")
    if not class_file:
        return "\n".join(["import org.customvision.*;", "", "// Fields in your vision subsystem", *lines])
    names = {"orange_pi_5_tags": "TagCameras", "jetson_objects": "ObjectCameras"}
    name = names.get(config.get("device_role"), "VisionCameras")
    owned = (["rig"] + [camera for camera in cameras if camera not in refs]
             if 1 <= len(refs) <= 4 else cameras)
    return "\n".join(["package frc.robot;", "", "import org.customvision.*;", "",
        "// Generated from the active vision configuration. Regenerate after changes.",
        f"public final class {name} implements AutoCloseable {{",
        *("  " + line for line in lines), "", "  @Override public void close() {",
        *(f"    {camera}.close();" for camera in owned), "  }", "}"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    parser.add_argument("--class-file", action="store_true",
                        help="Print a complete frc.robot source file for this device.")
    args = parser.parse_args()
    print(java(load_config(args.config), class_file=args.class_file))


if __name__ == "__main__":
    main()
