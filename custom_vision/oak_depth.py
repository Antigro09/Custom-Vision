"""Use the S2's registered Z measurements, without a host stereo matcher."""
import math

import numpy as np

from .oak import METHOD, OakFrame


def sample_depth(mm, box, options):
    """Robust center-patch estimate of the *visible surface*, never the box's far background."""
    x0, y0, x1, y1 = box
    h, w = mm.shape
    if not (0 < x0 < x1 < w and 0 < y0 < y1 < h):
        return None, "clipped_detection"
    u, v = (x0+x1)*.5, (y0+y1)*.5
    # Bound work per observation even for a robot covering almost the entire image.
    rx, ry = min(14, int((x1-x0)*.18)), min(14, int((y1-y0)*.18))
    if min(rx, ry) < 2:
        return None, "oak_small_patch"
    x, y = round(u), round(v)
    patch = mm[y-ry:y+ry+1, x-rx:x+rx+1]
    good = patch[(patch >= 1000*options["min_depth_m"]) & (patch <= 1000*options["max_depth_m"])]
    if good.size < max(12, patch.size*.65):
        return None, "oak_sparse_depth"
    z = float(np.median(good))
    errors = np.abs(good.astype(np.float32) - z)
    # Require a single dominant surface, including the immediate center. Holes,
    # an object edge, or a depth discontinuity should not produce a clean point.
    tolerance = max(30., z*.04)
    if (np.count_nonzero(errors <= tolerance) < .8*good.size
            or np.count_nonzero(np.abs(mm[y-1:y+2,x-1:x+2].astype(np.float32)-z) <= tolerance) < 5):
        return None, "oak_mixed_depth"
    return (z*.001, float(np.median(errors))*.0014826), None


class OakRanger:
    """Fit the existing robot-relative geometry and covariance path to on-device depth."""
    method = METHOD

    def __init__(self, settings):
        self.settings = settings

    def matches(self, pair, captured, shape):
        return isinstance(pair, OakFrame) and pair.matches(captured, shape) and np.allclose(
            pair.matrix, self.settings["binding"]["camera_matrix"], rtol=0, atol=.01)

    def estimates(self, pair, anchors, boxes):
        for box in boxes:
            value, error = sample_depth(pair.depth_mm, box, self.settings)
            if error:
                yield None, error
                continue
            z, spread = value
            # Registration/quantization errors are correlated across pixels. A
            # large patch does not justify dividing this by sqrt(sample count).
            sigma = math.hypot(spread, self.settings["depth_floor_std_m"],
                               self.settings["depth_std_per_m2"] * z*z)
            yield (z, sigma, None), None


def depth_coverage(mm, options):
    """Estimate usable depth area without a full-resolution mask on every read."""
    sample = mm[::8, ::8]
    valid = (sample >= options["min_depth_m"] * 1000) & (sample <= options["max_depth_m"] * 1000)
    return float(np.count_nonzero(valid)) / sample.size


def annotate_depth(detections, pair, options):
    """Expose Z even before the camera mount has been measured. No robot pose here."""
    measured = 0
    for d in detections:
        d.pop("oak_depth", None)
        if (d.get("ball_count", 1) != 1 or d.get("predicted") or d.get("temporal_recovery")
                or d.get("label") not in ("fuel", "robot")):
            continue
        box = d["bbox_xyxy"]
        target = d.get("robot_relative") or {}
        if target.get("valid") and target.get("method") == METHOD:
            z = target["optical_depth_m"]
        else:
            value, error = sample_depth(pair.depth_mm, box, options)
            if error:
                continue
            z = value[0]
        matrix = pair.matrix
        x = ((box[0]+box[2])*.5 - matrix[0, 2])*z / matrix[0, 0]
        y = ((box[1]+box[3])*.5 - matrix[1, 2])*z / matrix[1, 1]
        d["oak_depth"] = dict(frame="rgb_optical_right_down_forward", optical_depth_m=z,
                              surface_xyz_m=[float(x), float(y), z])
        measured += 1
    return dict(sequence=pair.sequence, skew_ms=pair.skew_ms, age_at_read_ms=pair.age_ms,
                measured=measured, depth_source="oak_d_s2_on_device",
                valid_fraction=depth_coverage(pair.depth_mm, options))
