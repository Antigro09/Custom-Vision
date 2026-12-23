"""Commissioning bindings for the small practice-robot NT side channels.

A binding is a change detector. It is neither authorization nor evidence of calibration.
All full schema-2, POI and typed topics are still published.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path


def signature(text):
    return int.from_bytes(hashlib.sha256(text.encode()).digest()[:6], "big")


def live_device(cfg):
    src = cfg["camera"]["source"]
    if cfg["camera"].get("backend") == "depthai":
        return (cfg.get("input_kind", "camera") == "camera" and src == "oak-d-s2-ff"
                and bool(cfg["camera"].get("oak", {}).get("binding")))
    return (cfg.get("input_kind", "camera") == "camera"
            and cfg["camera"].get("backend", "auto") in ("auto", "v4l2")
            and (type(src) is int or str(src).startswith("/dev/")))


def binding(cfg, revisions):
    tag = cfg["type"] == "apriltag"
    if not (live_device(cfg) and revisions["calibration_revision"]
            and revisions["mount_revision"] and (not tag or revisions["field_layout_revision"])):
        return 0
    if not tag and cfg.get("pickup", {}).get("mode") != "metric":
        return 0
    data = {key: cfg.get(key) for key in ("type", "name", "camera", "pickup", "geometry")}
    data.update(revisions)
    settings = dict(cfg.get("settings", {}))
    model = settings.pop("model_path", None)
    if model:
        h = hashlib.sha256()
        with Path(model).open("rb") as src:
            for block in iter(lambda: src.read(1024*1024), b""):
                h.update(block)
        settings["engine_sha256"] = h.hexdigest()
    data["settings"] = settings
    return signature(json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False))


def timing(payload):
    data = payload.get("timing", {})
    sigma_ms = data.get("capture_correction_uncertainty_ms")
    sigma = math.ceil(sigma_ms * 1000) if sigma_ms is not None and 0 <= sigma_ms <= 1000 else -1
    capture = payload.get("capture_server_us") or -1
    valid = bool(capture > 0 and payload.get("time_sync_valid")
                 and data.get("capture_correction_verified") and 0 <= sigma <= 10_000)
    return capture, sigma, valid


def tag_frame(payload, revision):
    """A single atomic, optional measured home pose. Full details stay on /result."""
    capture, sigma, verified = timing(payload)
    loc = payload.get("localization") or {}
    pose = loc.get("field_to_robot")
    valid = (revision and verified and payload.get("connected") and loc.get("valid")
             and pose and loc.get("inlier_tag_count", 0) > 0)
    base = [1, signature(payload["boot_id"]), payload["packet_seq"], capture, sigma, revision]
    if not valid:
        return base + [0]
    return base + [loc["inlier_tag_count"], *pose["translation_m"], *pose["rotation_quaternion_wxyz"],
                   loc["reprojection_error_px"], loc["ambiguity"]]


def main():
    from .config import load_config
    from .revisions import geometry_revisions
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("config", type=Path)
    cfg = load_config(cli.parse_args().config)
    for pipeline in cfg["pipelines"]:
        if not pipeline["enabled"]:
            continue
        key = "tagRevision" if pipeline["type"] == "apriltag" else "pickupRevision"
        revision = binding(pipeline, geometry_revisions(pipeline, cfg))
        print(f"# {pipeline['name']}")
        camera = pipeline["camera"]
        sigma = camera.get("capture_correction_uncertainty_ms")
        if revision and camera["capture_correction_verified"] and sigma is not None and sigma <= 10:
            print(f"{key}={revision}")
        else:
            print("# Observation only. Missing geometry, live camera configuration or timing verification.")


if __name__ == "__main__":
    main()
