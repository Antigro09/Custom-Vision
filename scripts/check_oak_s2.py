"""Read-only OAK-D S2 FF commissioning. No image storage, inference, NT or actuator output."""
import argparse
import json
import math
from pathlib import Path

import numpy as np

from custom_vision.config import finite, load_config
from custom_vision.oak import OakCapture, SOURCE
from custom_vision.oak_depth import depth_coverage, sample_depth


def check(camera, frames, reference_z_m=None, tolerance_m=None, export=None):
    """Inspect a flat textured target at the RGB optical axis with an exclusive USB handle."""
    if camera.get("backend") != "depthai" or camera.get("source") != SOURCE:
        raise ValueError("Use the OAK-D S2 fixed-focus profile")
    finite(frames, "frames", 10, 3600, integer=True)
    options = camera["oak"]
    if reference_z_m is not None:
        finite(reference_z_m, "reference Z", options["min_depth_m"], options["max_depth_m"])
    if tolerance_m is not None:
        if reference_z_m is None:
            raise ValueError("Supply --reference-z-m to compare a tolerance")
        finite(tolerance_m, "tolerance", .001, options["max_depth_m"])
    if export and (export.suffix != ".json" or export.exists() or export.is_symlink()):
        raise ValueError("Use a new .json calibration file. Existing files are never replaced.")
    cap = OakCapture(camera)
    stamps, ages, skews, coverage, depths = [], [], [], [], []
    try:
        # Let the device settle before timing and comparing the reference plane.
        for _ in range(10):
            cap.read()
        exported = cap.calibration()
        k = np.array(exported["camera_matrix"])
        u, v = k[:2, 2]
        box = [u - 42, v - 42, u + 42, v + 42]
        for _ in range(frames):
            cap.read()
            pair = cap.last_pair
            if not np.allclose(pair.matrix, k, atol=.01, rtol=0):
                raise ValueError("RGB projection changed during the check")
            if not stamps:
                first_seq = pair.sequence
            stamps.append(pair.captured_s)
            ages.append(pair.age_ms)
            skews.append(pair.skew_ms)
            coverage.append(depth_coverage(pair.depth_mm, options))
            measurement, _ = sample_depth(pair.depth_mm, box, options)
            if measurement is not None:
                depths.append(measurement[0])
        skipped = pair.sequence - first_seq + 1 - frames
    finally:
        cap.release()
    if stamps[-1] <= stamps[0] or skipped < 0:
        raise ValueError("Invalid clock or sequence")
    if len(depths) < .9 * frames:
        raise ValueError(f"Usable center depth in only {len(depths)}/{frames} frames. "
                         "Aim at a textured flat surface perpendicular to the RGB axis.")
    def stats(values):
        return dict(zip(("p50", "p95"), (round(float(v), 4) for v in np.percentile(values, [50, 95]))))
    result = dict(frames=frames, fps=round((frames-1)/(stamps[-1]-stamps[0]), 2),
                  skipped_rgb_sequences=skipped, rgb_depth_skew_ms=stats(skews),
                  age_at_read_ms=stats(ages), valid_depth_fraction=stats(coverage),
                  center_samples=len(depths), center_surface_z_m=stats(depths))
    # Effective rays of the actual undistorted crop, independent of mount pitch.
    # The mono overlap may be smaller, so verify useful depth at the image edges.
    fx, fy = k[0, 0], k[1, 1]
    rays = (u/fx, (exported["width"]-1-u)/fx, v/fy, (exported["height"]-1-v)/fy)
    result["rgb_half_angles_deg"] = dict(zip(("left", "right", "up", "down"),
                                             (round(math.degrees(math.atan(r)), 3) for r in rays)))
    if reference_z_m is not None:
        errors = np.asarray(depths) - reference_z_m
        result.update(reference_z_m=reference_z_m, median_bias_m=round(float(np.median(errors)), 4),
                      abs_error_m=stats(np.abs(errors)))
        error = np.percentile(np.abs(errors), 95)
        if tolerance_m is not None and error > tolerance_m:
            raise ValueError(f"Center Z p95 error {error:.4f} m exceeds {tolerance_m:.4f} m")
    if export:
        export.parent.mkdir(parents=True, exist_ok=True)
        with export.open("x", encoding="utf-8") as out:
            json.dump(exported, out, allow_nan=False, indent=2)
            out.write("\n")
        result["intrinsics_only"] = str(export)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path("config/v8-oak-d-s2.yaml"))
    parser.add_argument("--frames", type=int, default=150)
    parser.add_argument("--reference-z-m", type=float, help="Measured RGB-axis depth to the flat surface")
    parser.add_argument("--tolerance-m", type=float, help="Reject if p95 absolute center error is larger")
    parser.add_argument("--export", type=Path, help="New local intrinsics JSON, never edits the profile")
    args = parser.parse_args()
    try:
        cfg = load_config(args.config)
        cameras = [p["camera"] for p in cfg["pipelines"] if p["enabled"] and
                   p["camera"].get("backend") == "depthai"]
        if len(cameras) != 1:
            raise ValueError("Exactly one enabled OAK profile required")
        result = check(cameras[0], args.frames, args.reference_z_m, args.tolerance_m, args.export)
    except (OSError, RuntimeError, ValueError, ImportError) as exc:
        parser.exit(1, f"OAK check failed. {exc}\n")
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
