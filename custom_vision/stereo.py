"""Sparse stereo on synchronized, rectified observations. All distances in meters."""
from dataclasses import dataclass
import math
from pathlib import Path
import time

import cv2
import numpy as np

from .calibration import validate_calibration

FORMATS = ("sbs_left_first", "dual_v4l2", "rectified_sbs_left_first", "rectified_dual_v4l2")


@dataclass(frozen=True)
class Pair:
    left: np.ndarray
    right: np.ndarray
    captured_s: float


def is_dual(settings):
    return settings.get("format") in ("dual_v4l2", "rectified_dual_v4l2")


def _source(value):
    if type(value) is int and value >= 0:
        value = f"/dev/video{value}"
    if not isinstance(value, str) or not value.startswith("/dev/"):
        raise ValueError("dual stereo sources must be Linux video devices")
    return Path(value).resolve()


def validate_transport(camera):
    from .config import finite

    settings = camera["stereo"]
    if not isinstance(settings, dict) or settings.get("format") not in FORMATS:
        raise ValueError(f"stereo requires one of {FORMATS}")
    if is_dual(settings):
        if camera.get("backend") != "v4l2":
            raise ValueError("paired cameras require V4L2 and common hardware timestamps")
        if _source(camera["source"]) == _source(settings.get("right_source")):
            raise ValueError("dual stereo sources must be distinct")
        finite(settings.get("max_skew_ms"), "stereo.max_skew_ms", .01, 5.)
        if settings["max_skew_ms"] >= 500. / camera["fps"]:
            raise ValueError("stereo skew must be less than half a frame period")
    elif camera["width"] % 2:
        raise ValueError("packed stereo requires an even width")


def split_pair(image, captured_s, camera):
    """Accept only a matched pair from the V4L2 reader or a single packed frame."""
    if is_dual(camera["stereo"]):
        if not isinstance(image, tuple) or len(image) != 2:
            raise ValueError("dual stereo expects two synchronized frames")
        eyes = image
    else:
        if not isinstance(image, np.ndarray) or image.shape != (camera["height"], camera["width"], 3):
            raise ValueError("stereo capture must be one BGR side-by-side frame at configured size")
        middle = camera["width"] // 2
        eyes = image[:, :middle], image[:, middle:]
    width = camera["width"] if is_dual(camera["stereo"]) else camera["width"] // 2
    if not math.isfinite(captured_s) or not all(
            isinstance(eye, np.ndarray) and eye.dtype == np.uint8
            and eye.shape == (camera["height"], width, 3) for eye in eyes):
        raise ValueError("stereo image type or resolution mismatch")
    return Pair(*eyes, captured_s)


class DualCapture:
    """Pair by shared Linux monotonic V4L2 timestamps, never by host arrival order."""

    def __init__(self, left, right, max_skew_ms):
        self.streams = (left, right)
        self.skew_ms = max_skew_ms
        self.previous = [0., 0.]
        self.unpaired = 0
        self.last_capture_monotonic = 0.
        self.last_skew_ms = None

    @property
    def dropped_frames(self):
        return self.unpaired + sum(s.dropped_frames for s in self.streams)

    def read(self):
        deadline = time.monotonic() + 1.
        pending = [None, None]
        while time.monotonic() < deadline:
            for side, stream in enumerate(self.streams):
                if pending[side] is not None:
                    continue
                ok, frame = stream.read(timeout=max(0., deadline-time.monotonic()))
                if not ok:
                    return False, None
                stamp = stream.last_device_ms
                host = stream.last_capture_monotonic
                # Zero, file-relative, stale or repeated stamps cannot prove synchronization.
                if (not math.isfinite(stamp) or stamp <= self.previous[side]
                        or not 0 <= host*1000 - stamp <= 100):
                    raise ValueError("invalid V4L2 monotonic device timestamp")
                self.previous[side] = stamp
                pending[side] = (stamp, host, frame)
            diff = pending[0][0] - pending[1][0]
            if abs(diff) <= self.skew_ms:
                self.last_skew_ms = abs(diff)
                # The public clock event remains the left host frame read completion.
                self.last_capture_monotonic = pending[0][1]
                return True, (pending[0][2], pending[1][2])
            self.unpaired += 1
            pending[0 if diff < 0 else 1] = None
        return False, None

    def release(self):
        try:
            left = self.streams[0].release()
        finally:
            right = self.streams[1].release()
        return left is not False and right is not False


def rectification_parameters(calibration):
    """Allowlist only the values used to build OpenCV maps for raw input."""
    params = calibration.get("stereo_rectification")
    if not isinstance(params, dict):
        raise ValueError("raw stereo requires stereo_rectification from stereo_setup")
    result = {}
    for name in ("left", "right"):
        eye = params.get(name)
        if not isinstance(eye, dict):
            raise ValueError("missing raw lens calibration")
        lens = validate_calibration(dict(width=calibration["width"], height=calibration["height"],
                                         camera_matrix=eye.get("camera_matrix"),
                                         dist_coeffs=eye.get("dist_coeffs")))
        rotation = np.asarray(eye.get("rotation"), dtype=float)
        if (rotation.shape != (3, 3) or not np.isfinite(rotation).all()
                or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6)
                or np.linalg.det(rotation) < .999999):
            raise ValueError("invalid stereo rotation")
        result[name] = dict(camera_matrix=lens["camera_matrix"], dist_coeffs=lens["dist_coeffs"],
                            rotation=rotation.tolist())
    return result


class Rectifier:
    """Precompute compact fixed-point maps once per camera. No warp for verified rectified input."""

    def __init__(self, calibration, camera):
        self.maps = []
        if not camera["stereo"]["format"].startswith("rectified_"):
            for eye in rectification_parameters(calibration).values():
                self.maps.append(cv2.initUndistortRectifyMap(
                    np.asarray(eye["camera_matrix"]), np.asarray(eye["dist_coeffs"]),
                    np.asarray(eye["rotation"]), np.asarray(calibration["camera_matrix"], dtype=float),
                    (calibration["width"], calibration["height"]), cv2.CV_16SC2))

    def __call__(self, pair):
        if not self.maps:
            return pair
        left, right = (cv2.remap(image, *maps, interpolation=cv2.INTER_LINEAR)
                       for image, maps in zip((pair.left, pair.right), self.maps))
        return Pair(left, right, pair.captured_s)


def validate_stereo(settings, calibration, camera, geometry):
    from .config import finite

    validate_transport(camera)
    fields = {"baseline_m": (.005, 1.), "disparity_std_px": (.01, 10.),
              "min_depth_m": (.03, 20.), "max_depth_m": (.05, 20.),
              "surface_offset_m": (0., .5), "depth_floor_std_m": (.001, 1.),
              "height_tolerance_m": (.001, 1.)}
    options = {"right_source", "max_skew_ms"} if is_dual(settings) else set()
    method = settings.get("correspondence", "texture")
    if method not in ("texture","yellow_centers"):
        raise ValueError("unknown stereo correspondence method")
    if "correspondence" in settings:
        options.add("correspondence")
    if method == "yellow_centers":
        fields["ball_diameter_m"] = (.035,.40)
        if settings.get("surface_offset_m") != 0 or geometry.get("anchor","bbox_center")!="bbox_center":
            raise ValueError("yellow centers require bbox_center and zero surface offset")
    if set(settings) != set(fields) | {"format", "rectification_verified"} | options:
        raise ValueError("missing or unknown stereo settings")
    if settings["rectification_verified"] is not True:
        raise ValueError("verify synchronization and rectification before enabling stereo")
    for key, bounds in fields.items():
        finite(settings[key], "stereo."+key, *bounds)
    if settings["min_depth_m"] >= settings["max_depth_m"]:
        raise ValueError("invalid stereo depth limits")
    if geometry.get("anchor", "bbox_center") not in ("bbox_center", "mask_centroid"):
        raise ValueError("stereo needs a center anchor")
    intrinsics = validate_calibration(calibration)
    scale = 1 if is_dual(settings) else 2
    if (camera["width"] != scale*intrinsics["width"] or camera["height"] != intrinsics["height"]
            or any(intrinsics["dist_coeffs"])):
        raise ValueError("stereo requires zero-distortion rectified intrinsics for ONE eye")
    normalized = {k: settings[k] for k in fields}
    normalized["format"] = settings["format"]
    normalized["correspondence"] = method
    if not settings["format"].startswith("rectified_"):
        normalized["rectification"] = rectification_parameters(intrinsics)
        measured = finite(intrinsics.get("stereo_baseline_m"), "stereo_baseline_m", .005, 1.)
        if not math.isclose(settings["baseline_m"], measured, rel_tol=1e-5):
            raise ValueError("baseline differs from stereo calibration")
    elif "stereo_rectification" in calibration:
        raise ValueError("raw calibration file requires raw stereo format")
    return normalized


def _match(template, strip):
    # Score peaks at different disparities must be distinct. Repeated patterns,
    # textureless material, and an optimum cut off by the search edge are unsafe.
    if strip.shape[1] < template.shape[1]+5 or cv2.meanStdDev(template)[1][0, 0] < 5.:
        return None
    scores = cv2.matchTemplate(strip, template, cv2.TM_CCOEFF_NORMED)[0]
    best = int(scores.argmax())
    if best == 0 or best == len(scores)-1 or scores[best] < .82:
        return None
    lo, peak, hi = map(float, scores[best-1:best+2])
    scores[max(0, best-2):best+3] = -1
    if scores.max() > peak-.075:
        return None
    curvature = 2*peak-lo-hi
    if curvature < 1e-5:
        return None
    return best + .5*(hi-lo)/curvature


class StereoRanger:
    """Robust central patch consensus. All lengths refer to the rectified left optical center."""

    @staticmethod
    def matches(pair, captured, shape):
        return (pair is not None and pair.captured_s == captured
                and pair.left.shape == tuple(shape) and pair.right.shape == pair.left.shape)

    def __init__(self, settings, matrix):
        self.settings = settings
        self.fb = matrix[0, 0] * settings["baseline_m"]
        self.dmin = max(0, math.floor(self.fb/settings["max_depth_m"])-2)
        self.dmax = math.ceil(self.fb/settings["min_depth_m"])+2
        self.yellow = None
        if settings.get("correspondence") == "yellow_centers":
            # A lightweight right-eye color pass, never a second neural network.
            from .objects import ObjectPipeline
            self.yellow = ObjectPipeline(dict(backend="hsv",label="fuel",min_area_px=34,
                morphology_kernel=3,split_round_blobs=True,
                hsv_lower=[16,90,75],hsv_upper=[40,255,255]))

    def _disparity(self, left, right, x, y, radius):
        w = left.shape[1]
        side = 2*radius+1
        rows = slice(y-radius, y+radius+1)
        x -= radius
        low = max(0, x-self.dmax)
        high = x-self.dmin
        if high <= low:
            return None
        score = _match(left[rows, x:x+side], right[rows, low:high+side])
        if score is None:
            return None
        rx = low+round(score)
        start = rx+self.dmin
        backward = _match(right[rows, rx:rx+side], left[rows, start:min(w, rx+self.dmax+side)])
        if backward is None or abs(start+backward-x) > 1.:
            return None
        return x-low-score

    def _centers(self, pair, anchors, boxes):
        # For smooth yellow surfaces, a good center is usually a bad texture patch.
        # Refuse ambiguous assignments in *both* directions. Never infer range from
        # diameter: it is an independent veto on a measured binocular disparity.
        eyes = self.yellow.process(pair.right)
        h,w = pair.left.shape[:2]
        choices = [[] for _ in anchors]
        claims = [0]*len(eyes)
        # Matching permits at most four pixels of vertical displacement.
        # Use adjacent row bins, then keep the exact per-box tolerance below.
        bands = {}
        for j, detection in enumerate(eyes):
            band = math.floor(detection["center"][1] / 4)
            bands.setdefault(band, []).append(j)
        for i, ((u,v), box) in enumerate(zip(anchors,boxes)):
            x0,y0,x1,y1 = box
            width, height = x1-x0, y1-y0
            if (min(x0,y0,w-x1,h-y1)<1 or min(width,height)<9
                    or min(width,height)<.72*max(width,height)):
                continue
            tile = pair.left[int(y0):math.ceil(y1), int(x0):math.ceil(x1)]
            mask = cv2.inRange(cv2.cvtColor(tile,cv2.COLOR_BGR2HSV),
                               self.yellow.hsv_lower,self.yellow.hsv_upper)
            if not .4 <= cv2.countNonZero(mask)/mask.size <= .985:
                continue
            band = math.floor(v / 4)
            nearby = (j for k in (band-1, band, band+1) for j in bands.get(k, ()))
            for j in nearby:
                detection = eyes[j]
                rx,ry = detection["center"]
                a,b,c,d = detection["bbox_xyxy"]
                if min(a,b,w-c,h-d)<1 or abs(v-ry)>max(1.5,min(4.,.065*width)):
                    continue
                disparity = float(u-rx)
                if disparity<=0 or not self.settings["min_depth_m"]<=self.fb/disparity<=self.settings["max_depth_m"]:
                    continue
                right_width = c-a
                expected = disparity*self.settings["ball_diameter_m"]/self.settings["baseline_m"]
                if (abs(width-right_width)>max(2.,.20*width)
                    or max(abs(width-expected),abs(right_width-expected))>max(2.,.24*expected)):
                    continue
                claims[j]+=1
                choices[i].append((j,disparity,abs(v-ry),abs(width-right_width)))
        for matches in choices:
            if len(matches)!=1 or claims[matches[0][0]]!=1:
                yield None, "stereo_ambiguous_center" if matches else "stereo_no_center_match"
                continue
            _, disparity, dy, width_error = matches[0]
            z = self.fb/disparity
            uncertainty = max(.75,self.settings["disparity_std_px"],dy*.5,width_error*.2)
            sigma_z = math.hypot(self.settings["depth_floor_std_m"],z/disparity*uncertainty)
            yield (z,sigma_z,disparity), None

    def estimates(self, pair, anchors, boxes):
        if self.yellow is not None:
            yield from self._centers(pair,anchors,boxes)
            return
        left, right = (cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) for image in (pair.left, pair.right))
        for anchor, box in zip(anchors, boxes):
            x, y = map(round, anchor)
            # Keep all nine patches inside the detection, even for asymmetric masks.
            x0, y0, x1, y1 = map(float, box)
            margin = min(x-x0, y-y0, x1-x, y1-y, left.shape[1]-1-x, left.shape[0]-1-y)
            radius = min(6, int(margin)//2)
            if radius < 3:
                yield None, "stereo_patch_too_small"
                continue
            valid = []
            for dx in (-radius, 0, radius):
                for dy in (-radius, 0, radius):
                    disparity = self._disparity(left, right, x+dx, y+dy, radius)
                    if disparity is not None and disparity > 0:
                        valid.append(disparity)
            if len(valid) < 5:
                yield None, "stereo_insufficient_matches"
                continue
            median = float(np.median(valid))
            deviations = np.abs(np.asarray(valid)-median)
            if np.count_nonzero(deviations <= 1.) < max(5, math.ceil(.75*len(valid))):
                yield None, "stereo_inconsistent_disparity"
                continue
            depth = self.fb/median
            if not self.settings["min_depth_m"] <= depth <= self.settings["max_depth_m"]:
                yield None, "stereo_depth_out_of_range"
                continue
            sigma_px = max(self.settings["disparity_std_px"], 1.4826*float(np.median(deviations)))
            sigma_z = math.hypot(self.settings["depth_floor_std_m"], depth/median*sigma_px)
            yield (depth, sigma_z, median), None
