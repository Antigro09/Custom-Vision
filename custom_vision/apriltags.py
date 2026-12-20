"""AprilTag IDs and calibrated tag-to-camera poses.

Camera coordinates are OpenCV's +x right, +y down, +z forward. A pose maps
tag-local points into that camera frame; it is not a robot or field pose.
"""

from __future__ import annotations

import ctypes
import math
from pathlib import Path
from types import SimpleNamespace
import platform
import sys
import time
import warnings

import cv2
import numpy as np

from .calibration import validate_calibration


def tag_object_points(tag_size_m: float) -> np.ndarray:
    """Return pupil/AprilTag corners in OpenCV IPPE_SQUARE order.

    Pupil's homography maps (-1,+1), (+1,+1), (+1,-1), (-1,-1) to
    detection.corners. Preserve decoded orientation; never sort by pixels.
    https://github.com/pupil-labs/apriltags/blob/main/src/pupil_apriltags/bindings.py
    https://docs.opencv.org/4.x/d5/d1f/calib3d_solvePnP.html
    """
    half = tag_size_m / 2.0
    return np.array([[-half, half, 0], [half, half, 0],
                     [half, -half, 0], [-half, -half, 0]], dtype=np.float64)


def _positive_float(config: dict, key: str, default: float, *, zero_ok: bool = False) -> float:
    try:
        value = float(config.get(key, default))
    except (TypeError, ValueError) as exc:
        raise ValueError(f"apriltags.{key} must be a finite number") from exc
    if not math.isfinite(value) or value < 0 or (value == 0 and not zero_ok):
        raise ValueError(f"apriltags.{key} must be {'nonnegative' if zero_ok else 'positive'}")
    return value


def _pupil_threads(requested, system, arch, version, *, optimized=False):
    # The packaged 3.1.0 worker pool crashed on repeated restarts on both
    # ARM machines. Our pinned build uses a different task completion barrier.
    if (not optimized and version == "1.0.4.post11" and
            (system, arch) in (("darwin", "arm64"), ("linux", "aarch64"), ("linux", "arm64"))):
        return 1
    return requested


def _detect_gray(detector, gray):
    """Borrow one contiguous image for the duration of a synchronous detection.

    Only used with the version-pinned Pupil build. Do not hand this borrowed
    image to Detector.detect(), which frees its private input. Copy all tag data
    before destroying the C result array and never expose raw storage to callers.
    """
    from pupil_apriltags import bindings

    if not gray.flags.c_contiguous or gray.dtype != np.uint8 or gray.ndim != 2:
        raise ValueError("Expected contiguous uint8 grayscale")
    image = bindings._ImageU8(gray.shape[1], gray.shape[0], gray.strides[0],
                              gray.ctypes.data_as(ctypes.POINTER(ctypes.c_uint8)))
    lib = detector.libc
    lib.apriltag_detector_detect.restype = ctypes.POINTER(bindings._ZArray)
    lib.apriltag_detections_destroy.restype = None
    results = lib.apriltag_detector_detect(detector.tag_detector_ptr, ctypes.byref(image))
    if not results:
        raise RuntimeError("AprilTag detection failed")
    try:
        tags = []
        ref = ctypes.POINTER(bindings._ApriltagDetection)()
        for index in range(results.contents.size):
            bindings.zarray_get(results, index, ctypes.byref(ref))
            tag = ref.contents
            tags.append(SimpleNamespace(tag_id=tag.id, hamming=tag.hamming, decision_margin=tag.decision_margin,
                                        center=tag.c[:], corners=[point[:] for point in tag.p]))
        return tags
    finally:
        lib.apriltag_detections_destroy(results)


class AprilTagPipeline:
    """Detect tag36h11 by default; emit JSON-native results per frame.

    Calibration must describe the exact raw image resolution. Missing
    calibration and resolution mismatches retain pixel detections with an
    explicit invalid pose, rather than assuming a lens or scaling intrinsics.
    """

    def __init__(self, config: dict, calibration: dict | None = None):
        if not isinstance(config, dict):
            raise ValueError("apriltags configuration must be an object")
        if config.get('pose_device', 'cpu') != 'cpu':
            raise ValueError('CUDA pose requires the native backend')
        self.mode = config.get("mode", "3d")
        if self.mode not in ("2d", "3d"):
            raise ValueError("AprilTag mode must be 2d or 3d")
        self.known_tag_ids = set(config.get("known_tag_ids", []))
        self.skip_single_when_multi = config.get("skip_single_when_multi", False)
        self.tag_size_m = _positive_float(config, "tag_size_m", 0.1651)
        self.min_decision_margin = _positive_float(config, "min_decision_margin", 30.0, zero_ok=True)
        self.max_reprojection_error_px = _positive_float(config, "max_reprojection_error_px", 3.0)
        decimate = _positive_float(config, "quad_decimate", 1.0)
        threads = config.get("threads", 2)
        max_hamming = config.get("max_hamming", 0)
        if isinstance(threads, bool) or not isinstance(threads, int) or threads < 1:
            raise ValueError("apriltags.threads must be a positive integer")
        if isinstance(max_hamming, bool) or not isinstance(max_hamming, int) or not 0 <= max_hamming <= 2:
            raise ValueError("apriltags.max_hamming must be an integer from 0 to 2")
        self._decimate = decimate
        self.max_hamming = max_hamming
        family = config.get("tag_family", "tag36h11")
        supported = {"tag16h5", "tag25h9", "tag36h11", "tagCircle21h7", "tagCircle49h12",
                     "tagCustom48h12", "tagStandard41h12", "tagStandard52h13"}
        if not isinstance(family, str) or family not in supported:
            raise ValueError(f"Unsupported AprilTag family: {family!r}")
        self.calibration = validate_calibration(calibration) if calibration is not None else None
        self._object_points = tag_object_points(self.tag_size_m)
        self._batch = None
        self.last_timings = {}
        self._camera_matrix = None
        self._dist_coeffs = None
        if self.calibration is not None:
            self._camera_matrix = np.asarray(self.calibration["camera_matrix"], dtype=np.float64)
            self._dist_coeffs = np.asarray(self.calibration["dist_coeffs"], dtype=np.float64)
        if self.mode == "3d" and self.calibration is not None and config.get("batch_pose", False):
            try:
                from ._pose_batch import PoseBatch
            except ImportError as exc:
                raise RuntimeError("Build CPU pose support with scripts/build_pose_batch.sh") from exc
            self._batch = PoseBatch(self.tag_size_m, self._camera_matrix, self._dist_coeffs,
                                    self.max_reprojection_error_px)
        try:
            import pupil_apriltags
            from pupil_apriltags import Detector
        except ImportError as exc:
            raise RuntimeError("AprilTag detection requires pupil-apriltags; run scripts/setup_jetson.sh") from exc

        class OrderedDetector(Detector):
            # pupil-apriltags 1.0.4.post11 frees the family while the detector
            # still references its decode table. Detach it first, while live.
            # Let the binding remain the sole owner of both allocations.
            def __del__(self):
                pointer = getattr(self, "tag_detector_ptr", None)
                if pointer:
                    self.libc.apriltag_detector_clear_families.restype = None
                    self.libc.apriltag_detector_clear_families(pointer)
                    super().__del__()

        self._optimized = config.get("optimized_pupil", False)
        self.effective_threads = _pupil_threads(threads, sys.platform, platform.machine(),
                                                getattr(pupil_apriltags, "__version__", None),
                                                optimized=self._optimized)
        if self.effective_threads != threads:
            warnings.warn("Stock ARM Pupil 1.0.4.post11 uses one detector thread per camera "
                          "to avoid a worker crash during restart.", RuntimeWarning)
        options = {}
        if self._optimized:
            lib = Path(__file__).resolve().parents[1] / "build" / "pupil"
            if (getattr(pupil_apriltags, "__version__", None) != "1.0.4.post11"
                    or not (lib / "libapriltag.so").is_file()):
                raise RuntimeError("Optimized Pupil needs version 1.0.4.post11 and scripts/build_pupil.sh")
            options["searchpath"] = [lib]
        self.detector = OrderedDetector(families=family, nthreads=self.effective_threads, quad_decimate=decimate,
                                        refine_edges=1, debug=0, **options)
        if self._optimized and self.max_hamming < 2:
            # Pupil always builds the full two-bit lookup table. Rebuild just
            # the permitted error radius before starting any workers. The
            # per-result hamming filter below stays in force.
            lib = self.detector.libc
            pointer = self.detector.tag_detector_ptr
            lib.apriltag_detector_clear_families.restype = None
            lib.apriltag_detector_clear_families(pointer)
            lib.apriltag_detector_add_family_bits.restype = None
            lib.apriltag_detector_add_family_bits(pointer, self.detector.tag_families[family], self.max_hamming)
        self._gray = None
        self._recovery = None
        self._adaptive = bool(config.get("recover_tags", False))
        if self._adaptive:
            if not self._optimized:
                raise ValueError("recover_tags requires optimized_pupil")
            enable = self.detector.libc.cv_enable_tag_recovery
            enable.argtypes = (ctypes.c_void_p, ctypes.c_int)
            enable.restype = None
            enable(self.detector.tag_detector_ptr, 1)
            self._adaptive_matches = self.detector.libc.cv_recovery_matches
            self._adaptive_matches.argtypes = (ctypes.c_void_p,)
            self._adaptive_matches.restype = ctypes.c_int
            if decimate > 1:
                from .tag_recovery import TagRecovery
                self._recovery = TagRecovery()

    def close(self) -> None:
        """Retire the detector only after the pipeline's worker is stopped."""
        self.detector = self._batch = self._gray = None

    def _estimate_pose(self, corners: np.ndarray) -> dict:
        from .localization import estimate_tag_pose
        if self.mode == '2d' or self.calibration is None:
            return {'pose_valid': False, 'pose_attempted': False, 'pose_device': 'none',
                    'pose_invalid_reason': 'mode_2d' if self.mode == '2d' else 'no_calibration'}
        return dict(estimate_tag_pose(corners, self.tag_size_m, self._camera_matrix,
                                     self._dist_coeffs, self.max_reprojection_error_px),
                    pose_attempted=True, pose_device='cpu', pose_source='single_tag_pnp')

    def _accepted(self, tags):
        results = []
        for tag in tags:
            margin = float(tag.decision_margin)
            hamming = int(tag.hamming)
            if not math.isfinite(margin) or margin < self.min_decision_margin or hamming > self.max_hamming:
                continue
            corners = np.asarray(tag.corners, dtype=np.float64).reshape(4, 2)
            center = np.asarray(tag.center, dtype=np.float64).reshape(2)
            if not np.isfinite(corners).all() or not np.isfinite(center).all():
                continue
            detection = {"id": int(tag.tag_id), "decision_margin": margin, "hamming": hamming,
                         "center": center.tolist(), "corners": corners.tolist(), "pose_valid": False}
            results.append(detection)
        return results

    def _decode_crop(self, crop):
        # Each detector belongs to one serial camera worker. Never change the
        # scan scale until the full-frame call and its worker pool have joined.
        params = self.detector.tag_detector_ptr.contents
        previous = params.quad_decimate
        try:
            params.quad_decimate = 1.0
            return self._accepted(_detect_gray(self.detector, np.ascontiguousarray(crop)))
        finally:
            params.quad_decimate = previous

    def process(self, frame_bgr: np.ndarray) -> list[dict]:
        start = time.perf_counter()
        if (not isinstance(frame_bgr, np.ndarray) or frame_bgr.dtype != np.uint8
                or frame_bgr.ndim not in (2, 3) or (frame_bgr.ndim == 3 and frame_bgr.shape[2] != 3)
                or min(frame_bgr.shape[:2]) < 8):
            raise ValueError("AprilTag input must be a nonempty uint8 BGR or grayscale image, at least 8x8")
        if frame_bgr.ndim == 2:
            gray = frame_bgr
        elif self._optimized:
            # One caller per camera worker. The C detector finishes before reuse.
            self._gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY, dst=self._gray)
            gray = self._gray
        else:
            gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
        height, width = gray.shape
        if min(width, height) < 4 * self._decimate:
            raise ValueError("Frame is too small for a complete detector tile at this quad_decimate")
        pose_reason = None
        if self.mode == "2d":
            pose_reason = "2d_mode"
        elif self.calibration is None:
            pose_reason = "no_calibration"
        elif (width, height) != (self.calibration["width"], self.calibration["height"]):
            pose_reason = "calibration_resolution_mismatch"
        if self.detector is None:
            raise RuntimeError("Pupil AprilTag pipeline is closed")
        gray = np.ascontiguousarray(gray)
        prepared = time.perf_counter()
        tags = (_detect_gray(self.detector, gray) if self._optimized else
                self.detector.detect(gray, estimate_tag_pose=False))
        results = self._accepted(tags)
        adaptive_matches = self._adaptive_matches(self.detector.tag_detector_ptr) if self._adaptive else 0
        attempted = recovered = 0
        if self._recovery is not None:
            attempted, recovered = self._recovery.update(
                gray, results, self._decode_crop, start, allow=time.perf_counter()-start < .023)
        if (self.skip_single_when_multi and not pose_reason and
                len({d["id"] for d in results if d["id"] in self.known_tag_ids}) >= 2):
            pose_reason = "deferred_multitag"
        if pose_reason:
            for detection in results:
                detection.update(pose_invalid_reason=pose_reason, pose_attempted=False, pose_device="none")

        detected = time.perf_counter()
        if results and not pose_reason:
            # A single native call preserves order and performs both IPPE
            # branches plus refinement. A deferred MultiTag solve stays deferred.
            if self._batch is not None:
                poses = self._batch.solve(np.asarray([x["corners"] for x in results], np.float64))
                if len(poses) != len(results):
                    raise RuntimeError("Inconsistent tag pose count")
                for detection, pose in zip(results, poses):
                    detection.update(pose)
            else:
                for detection in results:
                    detection.update(self._estimate_pose(np.asarray(detection["corners"], np.float64)))
        finished = time.perf_counter()
        self.last_timings = {
            "preprocess_ms": (prepared - start) * 1000,
            "detect_ms": (detected - prepared) * 1000,
            "pose_ms": (finished - detected) * 1000 if results and not pose_reason else 0.,
            "total_ms": (finished - start) * 1000,
        }
        if self._adaptive:
            self.last_timings.update(adaptive_matches=adaptive_matches,
                                     recovery_attempts=attempted, recovered_tags=recovered)
        return results
