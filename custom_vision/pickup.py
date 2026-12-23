"""Small Jetson-to-roboRIO observation stream. This module never requests motion."""
import math
import time

import cv2
import numpy as np

from .localization import CV_TO_NWU, _rpy_rotation
from .practice import signature, timing

UNKNOWN, CLEAR, BLOCKED = 0, 1, 2
MAX_OBSTACLES = 12


def compact_frame(payload, pickup):
    """Encode one complete frame. The receiver cannot join stale topic fragments."""
    label = pickup["label"]
    mode = -1
    guard = UNKNOWN
    pixels, targets, obstacles = [], [], []
    w, h = payload.get("frame_size", [0, 0])
    capture, sigma_us, verified = timing(payload)
    revision = pickup.get("revision", 0)
    if payload.get("connected"):
        mode = 0
        for detection in payload["detections"]:
            if detection.get("label") != label:
                continue
            x0, y0, x1, y1 = detection["bbox_xyxy"]
            pixels.extend(((x0+x1)*.5, (y0+y1)*.5, x1-x0, y1-y0, detection["confidence"]))
        if pickup["mode"] == "metric" and revision:
            mode = 1
            if verified:
                mode = 2
            guard, discs = pickup.get("depth", (UNKNOWN, ()))
            if len(discs) > MAX_OBSTACLES:
                guard, discs = BLOCKED, ()
            for x, y, radius in discs:
                obstacles.extend((x, y, radius))
            for target in (payload.get("objects") or {}).get("targets", []):
                if not (target.get("label") == label and target.get("valid") and target.get("observed")
                        and not target.get("predicted") and target.get("method") in ("rectified_stereo_depth", "oak_aligned_depth")):
                    continue
                targets.extend((target["track_id"], *target["translation_m"],
                                target["uncertainty"]["max_position_std_m"],
                                target["confidence"], target["track_observations"]))
    return [1, signature(payload["boot_id"]), payload["packet_seq"], capture, sigma_us, revision,
            mode, guard, w, h, len(pixels)//5, len(targets)//7, len(obstacles)//3,
            *pixels, *targets, *obstacles]


class _VpiStereo:
    """JetPack VPI CUDA, 8-bit mono input and Q10.5 output. Never mask backend failures."""

    def __init__(self, size, disparities):
        try:
            import vpi
        except ImportError as error:
            raise RuntimeError("vpi_cuda requires the NVIDIA VPI Python binding on the Jetson") from error
        self.vpi = vpi
        self.disparities = disparities
        self.size = size
        self.output = None

    def compute(self, left, right):
        vpi = self.vpi
        # Create resources on the single thread which owns all depth submissions.
        if self.output is None:
            self.output = vpi.Image(self.size, vpi.Format.S16)
            self.confidence = vpi.Image(self.size, vpi.Format.U16)
            self.stream = vpi.Stream()
        with self.stream, vpi.Backend.CUDA:
            a, b = vpi.asimage(left, vpi.Format.U8), vpi.asimage(right, vpi.Format.U8)
            vpi.stereodisp(a, b, out=self.output, out_confmap=self.confidence,
                           maxdisp=self.disparities, window=5, confthreshold=32767)
        self.stream.sync()
        disp = self.output.cpu()
        confidence = self.confidence.cpu()
        return self.convert(disp,confidence,self.size)

    @staticmethod
    def convert(disp, confidence, size):
        if (disp.dtype != np.int16 or confidence.dtype != np.uint16
                or disp.shape != size[::-1] or confidence.shape != disp.shape):
            raise RuntimeError("Unexpected VPI output. Refusing obstacle clearance.")
        result = disp.astype(np.float32) * (1./32)
        result[confidence<32767] = -1
        return result


class DepthWatch:
    """Reduced-resolution obstacle observations. Missing disparity is unknown space.

    Raised regions generate inflated circular envelopes for local replanning. A
    close return blocks independently of the detector's class or selected ball.
    This optical check is supplemental and has no visibility behind the camera.
    """

    def __init__(self, cfg):
        calibration = cfg["calibration_data"]
        mount = cfg["robot_to_camera"]
        self.origin = np.asarray(mount["translation_m"], float)
        self.rotation = _rpy_rotation(np.asarray(mount["rotation_rpy_deg"], float)) @ CV_TO_NWU
        self.height = cfg["pickup"]["obstacle_height_m"]
        self.coverage = cfg["pickup"]["minimum_coverage"]
        self.stop_x = cfg["pickup"]["stop_x_m"]
        self.half_width = cfg["pickup"]["half_width_m"]
        self.backend = cfg["pickup"].get("depth_backend", "sgbm")
        self.overlap = cfg["pickup"].get("overlap_depth", True)
        oak = self.backend == "depthai"
        settings = cfg["camera"]["oak" if oak else "stereo"]
        self.min_depth = settings["min_depth_m"]
        self.max_depth = settings["max_depth_m"]
        w, h = calibration["width"], calibration["height"]
        scale = .25 if oak else min(1., 416/w)
        width, height = round(w*scale), round(h*scale)
        self.size = (width, height)
        self._scale = (w / width, h / height)
        self.candidates = []
        k = np.asarray(calibration["camera_matrix"])
        if not oak:
            self._init_matcher(cfg, k, width, height, w)
        else:
            self._depth_mm = np.empty((height, width), np.uint16)
        v, u = np.indices((height, width), dtype=np.float32)
        self.rays = np.stack((((u+.5)*w/width-.5-k[0, 2])/k[0, 0],
                              ((v+.5)*h/height-.5-k[1, 2])/k[1, 1],
                              np.ones_like(u)), axis=2).astype(np.float32) @ self.rotation.T.astype(np.float32)
        self.kernel = np.ones((3,3), np.uint8)
        self.motion = self.last_motion = None
        if cfg["pickup"].get("visual_odometry", False):
            from .visual_odometry import StereoMotion
            self.motion = StereoMotion(cfg, self.size, self.rotation, self.origin)

    def _init_matcher(self, cfg, k, width, height, w):
        self.fb = float(k[0, 0] * width/w * cfg["camera"]["stereo"]["baseline_m"])
        disparities = 16*math.ceil((self.fb/self.min_depth+1)/16)
        if disparities >= width*.4 or min(width, height) < 80:
            raise ValueError("depth search window too wide for this camera mode")
        if self.backend == "sgbm":
            self.matcher = cv2.StereoSGBM_create(
                minDisparity=0, numDisparities=disparities, blockSize=5, P1=200, P2=800,
                disp12MaxDiff=1, uniquenessRatio=12, speckleWindowSize=40, speckleRange=2,
                mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
        elif self.backend == "vpi_cuda":
            self.matcher = _VpiStereo(self.size,disparities)
        else:
            raise ValueError("pickup.depth_backend must be sgbm or vpi_cuda")
        self._mono = [np.empty(self.size[::-1],np.uint8) for _ in range(2)]
        self._small = np.empty((*self.size[::-1],3),np.uint8)

    def observe(self, pair):
        start = time.monotonic()
        if self.backend == "depthai":
            # Keep invalid zeros and edges intact. Never smooth through an obstacle.
            cv2.resize(pair.depth_mm, self.size, dst=self._depth_mm,
                       interpolation=cv2.INTER_NEAREST_EXACT)
            z = self._depth_mm.astype(np.float32) * .001
            near = (z > 0) & (z < self.min_depth)
            result = self._regions(z, (z >= self.min_depth) & (z <= self.max_depth), near)
            self.last_ms = (time.monotonic()-start)*1000
            return result
        for image, dst in zip((pair.left, pair.right),self._mono):
            cv2.resize(image,self.size,dst=self._small,interpolation=cv2.INTER_AREA)
            cv2.cvtColor(self._small,cv2.COLOR_BGR2GRAY,dst=dst)
        disparity = self.matcher.compute(*self._mono)
        if self.backend == "sgbm":
            disparity = disparity.astype(np.float32)*(1./16)
        result = self.regions(disparity)
        if self.motion is not None:
            self.last_motion = self.motion.observe(self._mono[0], disparity, pair.captured_s,
                                                   blocked=result[0] == BLOCKED)
        self.last_ms = (time.monotonic()-start)*1000
        return result

    def regions(self, disparity):
        self.candidates = []
        w, h = self.size
        if disparity.shape != (h,w):
            return UNKNOWN, []
        near = disparity > self.fb/self.min_depth
        valid = np.isfinite(disparity) & (disparity >= self.fb/self.max_depth) & ~near
        z = np.zeros_like(disparity,dtype=np.float32)
        np.divide(self.fb,disparity,where=valid,out=z)
        return self._regions(z, valid, near)

    def _regions(self, z, valid, near):
        self.candidates = []
        candidates = []
        w, h = self.size
        band = np.s_[int(h*.30):int(h*.85),int(w*.32):int(w*.78)]
        if np.count_nonzero(near[band])>=8:
            return BLOCKED, []
        # Keep the central approach corridor observable in every sector. Sparse,
        # washed out or occluded images are never a clear-to-move indication.
        band = valid[int(h*.3):int(h*.8), int(w*.32):int(w*.78)]
        covered = all(float(sector.mean()) >= self.coverage for sector in np.array_split(band, 4, axis=1))
        height = self.origin[2] + z*self.rays[:, :, 2]
        raised = (valid & (height > self.height)).astype(np.uint8)
        mask = cv2.morphologyEx(raised, cv2.MORPH_OPEN, self.kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel, iterations=2)
        count, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
        if count > 128:
            return UNKNOWN, []
        discs = []
        status = CLEAR if covered else UNKNOWN
        for index, (x, y, dx, dy, area) in enumerate(stats[1:], 1):
            if area < 25 or min(dx, dy) < 4:
                continue
            roi = np.s_[y:y+dy, x:x+dx]
            use = (labels[roi] == index) & (raised[roi] > 0)
            if use.sum() < 16:
                status = UNKNOWN if status == CLEAR else status
                continue
            points = self.origin + self.rays[roi][use]*z[roi][use, None]
            forward, left = points[:, 0], points[:, 1]
            if np.count_nonzero((forward > 0) & (forward < self.stop_x)
                                & (np.abs(left) < self.half_width)) >= 8:
                status = BLOCKED
            # Enclose the observed face. Unseen backs are not free passage.
            low = points[:, :2].min(axis=0)
            high = points[:, :2].max(axis=0)
            center = (low+high)*.5
            radius = float(np.linalg.norm(high-low)*.5 + .12)
            # Reuse measured faces for the preview. Never label a raised return
            # as a robot solely from its dimensions or feed it into FUEL geometry.
            span = float(high[1] - low[1])
            if .35 <= span <= 1.55 and float(np.ptp(points[:, 2])) >= .16:
                sx, sy = self._scale
                candidates.append(dict(label="robot-sized obstacle", span_m=span,
                    bbox_xyxy=[float(x*sx), float(y*sy), float((x+dx)*sx), float((y+dy)*sy)],
                    face_xy_m=center.tolist(), radius_m=radius, frame="robot_relative_at_capture_wpilib_nwu"))
            discs.append((float(center[0]), float(center[1]), max(.16, radius)))
            if len(discs) > MAX_OBSTACLES:
                return BLOCKED, []
        self.candidates = candidates
        return status, discs
