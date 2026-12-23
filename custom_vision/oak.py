"""OAK-D S2 fixed-focus input. Only BGR and already aligned metric depth reach consumers.

DepthAI is optional and imported only when opening this camera. Other hardware
(including the Orange Pi) does not need its USB rules, firmware or libraries.
"""
from contextlib import ExitStack
from dataclasses import dataclass
from datetime import timedelta
import hashlib
import re
import time

import numpy as np

from .calibration import validate_calibration
from .config import boolean, finite, mapping

SOURCE = "oak-d-s2-ff"
MODE = (1280, 720)
MONO_MODE = (640, 400)
METHOD = "oak_aligned_depth"
# Use the actual transformed projection, not a 12 MP EEPROM K or the old webcam K.
CALIBRATION_SOURCE = "oak-d-s2-ff:CAM_A:undistorted:1280x720:mono640x400:v1"


def validate_oak(pipeline, role):
    camera = pipeline["camera"]
    if (role != "jetson_objects" or pipeline["type"] != "object"
            or pipeline.get("input_kind", "camera") != "camera"
            or camera["source"] != SOURCE):
        raise ValueError(f"depthai requires a Jetson object pipeline with camera.source {SOURCE}")
    if ((camera["width"], camera["height"]) != MODE or camera["fps"] != 30
            or any(key in camera for key in ("stereo", "fourcc", "v4l2_buffers"))
            or camera.get("controls") or camera.get("capture_latency_offset_ms", 0)):
        raise ValueError("OAK requires 1280x720 at 30 FPS, native controls and per-frame timing only")
    options = mapping(camera.get("oak"), "camera.oak")
    allowed = {"min_depth_m", "max_depth_m", "max_skew_ms", "auto_exposure", "exposure_us", "iso",
               "depth_floor_std_m", "depth_std_per_m2", "surface_offset_m", "height_tolerance_m"}
    if "binding" in options:
        raise ValueError("OAK binding must come from a live factory calibration export")
    if set(options) - allowed:
        raise ValueError("Unknown camera.oak setting. Check the fixed-focus profile.")
    finite(options.get("min_depth_m"), "oak.min_depth_m", .1, 2)
    finite(options.get("max_depth_m"), "oak.max_depth_m", options["min_depth_m"] + .1, 15)
    finite(options.get("max_skew_ms"), "oak.max_skew_ms", .1, 15)
    boolean(options.setdefault("auto_exposure", True), "oak.auto_exposure")
    finite(options.setdefault("exposure_us", 5000), "oak.exposure_us", 100, 30000, integer=True)
    finite(options.setdefault("iso", 400), "oak.iso", 100, 1600, integer=True)
    pickup = pipeline.get("pickup", {})
    if pickup and (pickup.get("mode") != "metric" or pickup.get("depth_backend") != "depthai"
                   or pickup.get("visual_odometry")):
        raise ValueError("OAK pickup uses metric depthai only, without host stereo odometry")
    if not pickup:
        if (pipeline.get("robot_to_camera") is not None or pipeline.get("calibration_data") is not None
                or camera["capture_correction_verified"]):
            raise ValueError("OAK camera-only mode cannot claim a calibrated robot binding")
        return
    if camera["capture_correction_verified"] and camera.get("capture_correction_uncertainty_ms") is None:
        raise ValueError("OAK verified timing requires measured capture uncertainty")
    if pipeline.get("geometry", {}).get("anchor", "bbox_center") != "bbox_center":
        raise ValueError("OAK FUEL depth requires bbox_center")
    for key, lo, hi in (("depth_floor_std_m", .001, 1), ("depth_std_per_m2", .0001, 1),
                        ("surface_offset_m", 0, .25), ("height_tolerance_m", .01, .5)):
        finite(options.get(key), "oak."+key, lo, hi)
    calibration = validate_calibration(pipeline.get("calibration_data"))
    digest = calibration.get("device_sha256")
    if ((calibration["width"], calibration["height"]) != MODE or any(calibration["dist_coeffs"])
            or calibration.get("source") != CALIBRATION_SOURCE or not isinstance(digest, str)
            or not re.fullmatch("[0-9a-f]{64}", digest)):
        raise ValueError("OAK requires its own undistorted CAM_A factory calibration export")
    options["binding"] = {"device_sha256": digest, "camera_matrix": calibration["camera_matrix"]}


def _check_device(dai, device, binding):
    if device.getPlatform() != dai.Platform.RVC2:
        raise RuntimeError("OAK-D S2 requires the RVC2 platform")
    if device.getUsbSpeed() not in (dai.UsbSpeed.SUPER, dai.UsbSpeed.SUPER_PLUS):
        raise RuntimeError("OAK-D S2 needs a USB 3 data cable and SuperSpeed port for RGB + depth")
    names = [re.sub("[^A-Z0-9]", "", str(n).upper())
             for n in (device.getDeviceName(), device.getProductName())]
    cameras = {f.socket: f for f in device.getConnectedCameraFeatures()}
    rgb, left, right = (cameras.get(s) for s in (dai.CameraBoardSocket.CAM_A,
                                                 dai.CameraBoardSocket.CAM_B,
                                                 dai.CameraBoardSocket.CAM_C))
    if (not any("OAKDS2" in n for n in names) or rgb is None or rgb.hasAutofocus
            or rgb.sensorName.upper() != "IMX378"
            or any(f is None or f.sensorName.upper() != "OV9282" for f in (left, right))):
        raise RuntimeError("Expected fixed-focus OAK-D S2 with IMX378 on A and OV9282 on B/C")
    identity = device.getDeviceId()
    if not identity:
        raise RuntimeError("OAK reported no device identity")
    digest = hashlib.sha256(identity.encode()).hexdigest()
    if binding and digest != binding["device_sha256"]:
        raise RuntimeError("OAK camera differs from the commissioned unit")
    return digest


def build_graph(dai, pipeline, camera):
    """RVC2 performs rectification, stereo matching, RGB alignment and synchronization."""
    rgb, left, right = (pipeline.create(dai.node.Camera).build(socket) for socket in
                        (dai.CameraBoardSocket.CAM_A, dai.CameraBoardSocket.CAM_B, dai.CameraBoardSocket.CAM_C))
    oak = camera["oak"]
    # Fixed-focus hardware. Do not send a lens-position or autofocus command.
    if oak["auto_exposure"]:
        rgb.initialControl.setAutoExposureEnable()
    else:
        rgb.initialControl.setManualExposure(oak["exposure_us"], oak["iso"])
    fps = camera["fps"]
    color = rgb.requestOutput(size=MODE, type=dai.ImgFrame.Type.NV12, fps=fps, enableUndistortion=True)
    stereo = pipeline.create(dai.node.StereoDepth)
    stereo.setDefaultProfilePreset(dai.node.StereoDepth.PresetMode.DEFAULT)
    stereo.setLeftRightCheck(True)
    stereo.setExtendedDisparity(True)
    stereo.setSubpixel(False)
    stereo.initialConfig.setDepthUnit(dai.LengthUnit.MILLIMETER)
    left.requestOutput(size=MONO_MODE, fps=fps).link(stereo.left)
    right.requestOutput(size=MONO_MODE, fps=fps).link(stereo.right)
    color.link(stereo.inputAlignTo)
    sync = pipeline.create(dai.node.Sync)
    sync.setRunOnHost(False)
    sync.setSyncThreshold(timedelta(milliseconds=oak["max_skew_ms"]))
    sync.setSyncAttempts(-1)
    color.link(sync.inputs["rgb"])
    stereo.depth.link(sync.inputs["depth"])
    return sync.out.createOutputQueue(maxSize=1, blocking=False)


@dataclass(frozen=True)
class OakFrame:
    captured_s: float  # Host read event, as in schema 2
    age_ms: float      # Correction back to the older exposure in this pair
    skew_ms: float
    sequence: int
    depth_mm: np.ndarray
    matrix: np.ndarray

    def matches(self, captured_s, shape):
        return self.captured_s == captured_s and self.depth_mm.shape == tuple(shape[:2])


class BadTimestamp(ValueError):
    """One invalid group should not cause a device reboot."""


def unpack(dai, messages, settings, previous, host_clock=time.monotonic):
    """Reject a bad group atomically. Never latch depth across reads."""
    color, depth = messages["rgb"], messages["depth"]
    color_ts, depth_ts = color.getTimestamp(), depth.getTimestamp()
    now = dai.Clock.now()
    captured = host_clock()
    skew = abs((color_ts-depth_ts).total_seconds()) * 1000
    age = (now - min(color_ts, depth_ts)).total_seconds() * 1000
    if max(color_ts, depth_ts) > now or skew > settings["max_skew_ms"] or age > 100:
        raise BadTimestamp("OAK expired, future or unsynchronized RGB/depth")
    sequence = color.getSequenceNum()
    if previous and (sequence <= previous[0] or color_ts <= previous[1] or depth_ts <= previous[2]):
        raise BadTimestamp("OAK duplicate or out-of-order RGB/depth")
    rgb_t, depth_t = color.getTransformation(), depth.getTransformation()
    if (not rgb_t.isValid() or not depth_t.isValid() or rgb_t.getSize() != MODE
            or depth_t.getSize() != MODE or not depth_t.isAlignedTo(rgb_t)):
        raise ValueError("OAK depth is not aligned to the undistorted RGB output")
    matrix = np.asarray(rgb_t.getIntrinsicMatrix(), dtype=np.float64)
    if (matrix.shape != (3, 3) or not np.isfinite(matrix).all()
            or not (0 < matrix[0, 0] and 0 < matrix[1, 1] and 0 <= matrix[0, 2] < MODE[0]
                    and 0 <= matrix[1, 2] < MODE[1])
            or np.any(np.abs(matrix[[0,1,2,2,2], [1,0,0,1,2]] - [0,0,0,0,1]) > 1e-5)):
        raise ValueError("OAK invalid RGB intrinsics")
    if settings.get("binding") and not np.allclose(
            matrix, settings["binding"]["camera_matrix"], rtol=0, atol=.01):
        raise ValueError("OAK factory projection changed since commissioning")
    if depth.getType() != dai.ImgFrame.Type.RAW16 or color.getType() != dai.ImgFrame.Type.NV12:
        raise ValueError("OAK expected NV12 and millimeter RAW16")
    mm = depth.getFrame()
    bgr = color.getCvFrame()
    if (mm.dtype != np.uint16 or mm.shape != MODE[::-1]
            or bgr.dtype != np.uint8 or bgr.shape != (*MODE[::-1], 3)):
        raise ValueError("OAK unexpected RGB or depth format")
    return bgr, OakFrame(captured, age, skew, sequence, mm, matrix), (sequence, color_ts, depth_ts)


class OakCapture:
    """One USB owner with latest-only delivery and bounded waits across unplug/reload."""
    def __init__(self, settings, dai=None):
        if dai is None:
            try:
                import depthai as dai
            except ImportError as exc:
                raise RuntimeError("OAK requires the optional depthai 3.13.0 package") from exc
        self.dai = dai
        self.settings = settings["oak"]
        self.previous = self.last_pair = None
        self.dropped_frames = 0
        self._stack = ExitStack()
        try:
            devices = dai.Device.getAllAvailableDevices()
            if not devices:
                raise RuntimeError("Waiting for OAK-D S2 fixed focus on USB 3")
            if len(devices) != 1:
                raise RuntimeError("Connect only the commissioned OAK-D S2 to this Jetson")
            device = self._stack.enter_context(dai.Device(devices[0], dai.UsbSpeed.SUPER))
            self.digest = _check_device(dai, device, self.settings.get("binding"))
            self.pipeline = self._stack.enter_context(dai.Pipeline(device))
            self.queue = build_graph(dai, self.pipeline, settings)
            self.pipeline.start()
        except Exception as exc:
            self.release()
            raise RuntimeError(str(exc)) from exc

    def read(self):
        self.last_pair = None
        try:
            timeout = timedelta(seconds=2 if self.previous is None else 1)
            for attempt in range(3):
                group = self.queue.get(timeout)
                if group is None:
                    raise RuntimeError("OAK timed out waiting for synchronized RGB and depth")
                try:
                    bgr, pair, stamp = unpack(self.dai, group, self.settings, self.previous)
                    break
                except BadTimestamp:
                    # Give a transient late frame two chances to recover. The
                    # independent watchdog invalidates the last result meanwhile.
                    if attempt == 2:
                        raise
                    timeout = timedelta(milliseconds=100)
        except Exception as exc:
            raise RuntimeError(f"OAK capture failed: {exc}") from exc
        if self.previous:
            self.dropped_frames += max(0, stamp[0] - self.previous[0] - 1)
        self.last_capture_monotonic = pair.captured_s
        self.last_pair = pair
        self.previous = stamp
        return True, bgr

    def calibration(self):
        if self.last_pair is None:
            raise RuntimeError("Read a synchronized OAK frame first")
        return validate_calibration(dict(source=CALIBRATION_SOURCE, device_sha256=self.digest,
            width=MODE[0], height=MODE[1], camera_matrix=self.last_pair.matrix.tolist(), dist_coeffs=[0.]*5))

    def release(self):
        self.last_pair = None
        try:
            self._stack.close()
        except RuntimeError:
            return False
        return True
