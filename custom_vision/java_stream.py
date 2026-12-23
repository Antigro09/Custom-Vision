"""One bounded, coherent NT raw packet per image for the Java season API.

Layout is documented in Custom-Vision-Java/docs/SEASON.md. All geometry exposed
here is NWU, even for the legacy right-positive object and POI image angles.
Full /result JSON, pickup_v1 and practice_pose_v1 remain independent consumers.
"""
from functools import lru_cache
from struct import Struct

from .practice import signature, timing

HEADER = Struct("<4sBBHH8qi4f4B")
TAG = Struct("<i13fBfB")
TRANSFORM = Struct("<7f")
OBJECT = Struct("<i8fB")
METRIC = Struct("<qI10f")
POSE = Struct("<2fB")
POINT = Struct("<i5fB")
QUALITY = Struct("<2f")
MOTION = Struct("<q3fI2f")
DISC = Struct("<3f")
INT = Struct("<i")
V1_TARGETS, MAX_DISCS, MAX_POINTS = 32, 12, 16
# Match FrameDecoder. A malformed or oversized transport must fail explicitly.
MAX_PACKET_BYTES = 1 << 20
OBJECT_COUNT = Struct("<I")
_hash = lru_cache(maxsize=128)(signature)


def camera_info(cfg, revisions, boot, source, binding):
    """Static calibration and mount, published once per boot. No device paths."""
    from .calibration import validate_calibration
    from .localization import validate_robot_to_camera
    layout = revisions.get("field_layout_revision")
    calibration = cfg.get("calibration_data")
    mount = validate_robot_to_camera(cfg.get("robot_to_camera"))
    optics, distortion = [0.]*6, []
    if calibration:
        c = validate_calibration(calibration)
        k = c["camera_matrix"]
        optics = [k[0][0], k[1][1], k[0][2], k[1][2], c["width"], c["height"]]
        distortion = c["dist_coeffs"]
    extrinsics = [1, *mount["translation_m"], *mount["rotation_rpy_deg"]] if mount else [0.]*7
    tag_size = cfg["settings"].get("tag_size_m", .1651) if cfg["type"] == "apriltag" else 0.
    baseline = cfg["camera"].get("stereo", {}).get("baseline_m") if calibration else 0.
    return [1, _hash(boot), source, binding, _hash(layout) if layout else 0,
            *optics, *extrinsics, tag_size, baseline or 0., len(distortion), *distortion]


def _string(value):
    value = value.encode("utf-8")
    if not 1 <= len(value) <= 255:
        raise ValueError("camera_v1 names must be 1-255 bytes")
    return bytes((len(value),)) + value


def _transform(value):
    return TRANSFORM.pack(*value["translation_m"], *value["rotation_quaternion_wxyz"])


def _tag(out, d):
    camera = d.get("camera_to_target") if d.get("pose_valid") else None
    robot = d.get("robot_to_target") if camera else None
    flags = (int(d.get("angle_source") == "calibrated") | (2 if camera else 0)
             | (4 if robot else 0) | (8 if d.get("pose_ambiguous") else 0))
    out.extend(TAG.pack(d["id"], *d["center"], d["yaw_deg"], d["pitch_deg"], d["area_pct"],
                        *d["corners"][0], *d["corners"][1], *d["corners"][2], *d["corners"][3],
                        d["hamming"], d["decision_margin"], flags))
    if camera:
        out.extend(_transform(camera))
        out.extend(QUALITY.pack(d["pose_ambiguity"], d["reprojection_error_px"]))
    if robot:
        out.extend(_transform(robot))


def _object(out, d, target, selected):
    x0, y0, x1, y1 = d["bbox_xyxy"]
    angles = d.get("yaw_deg") is not None and d.get("pitch_deg") is not None
    stereo = target and target.get("method") == "rectified_stereo_depth"
    aligned = target and target.get("method") == "oak_aligned_depth"
    if aligned and "disparity_px" in target:
        raise ValueError("OAK depth has no host disparity field")
    count = d.get("ball_count", 1)
    if type(count) is not int or not 1 <= count <= 0x7fffffff:
        raise ValueError("invalid camera_v1 member count")
    if count > 1 and (target or d.get("label") != "fuel"):
        raise ValueError("FUEL image groups cannot carry a metric track")
    flags = (int(angles) | (2 if target else 0) | (4 if stereo else 0)
             | (8 if target and selected == target["track_id"] else 0) | (16 if count > 1 else 0)
             | (32 if aligned else 0))
    out.extend(OBJECT.pack(d.get("class_id", -1), x0, y0, x1, y1, d["confidence"],
                           -d["yaw_deg"] if angles else 0., d["pitch_deg"] if angles else 0.,
                           float(d.get("area_px", (x1-x0)*(y1-y0))), flags))
    out.extend(_string(d["label"]))
    if count > 1:
        out.extend(OBJECT_COUNT.pack(count))
    if target:
        out.extend(METRIC.pack(target["track_id"], target["track_observations"],
                               *target["translation_m"], target["uncertainty"]["max_position_std_m"],
                               *target["approach"]["translation_m"],
                               target.get("optical_depth_m", 0.), target.get("depth_std_m", 0.),
                               target.get("disparity_px", 0.)))


def encode(payload, binding, source, depth=None, motion=None):
    """Encode already solved measurements. Never synthesize a pose from scalar topics."""
    tag = payload["type"] == "apriltag"
    connected = bool(payload["connected"])
    loc = payload.get("localization") or {}
    ids = loc.get("used_tag_ids") or ()
    pose = (tag and connected and loc.get("valid") and loc.get("field_to_robot")
            and loc.get("field_to_camera") and ids and len(ids) == loc.get("inlier_tag_count"))
    detections = payload["detections"] if connected else ()
    poi = payload.get("poi") or {}
    points = [p for p in poi.get("targets", ()) if connected and p.get("valid")]
    guard, discs = depth if depth and connected and not tag else (0, ())
    if len(discs) > MAX_DISCS:
        guard, discs = 2, ()
    extended = not tag and (len(detections) > V1_TARGETS
                            or any(d.get("ball_count", 1) != 1 for d in detections))
    if (tag and len(detections) > V1_TARGETS) or len(points) > MAX_POINTS or (pose and len(ids) > V1_TARGETS):
        raise ValueError("camera_v1 capacity exceeded")
    if not connected or tag or guard == 2:
        motion = None
    capture, sigma, verified = timing(payload)
    width, height = payload.get("frame_size", (0, 0))
    flags = (int(connected) | (2 if tag else 0) | (4 if verified else 0)
             | (8 if pose else 0) | (16 if motion else 0))
    layout = payload.get("field_layout_revision")
    out = bytearray(HEADER.pack(
        b"CV02" if extended else b"CV01", flags, guard, width, height, _hash(payload["boot_id"]), payload["packet_seq"],
        payload["frame_id"], capture, payload["capture_monotonic_us"], binding,
        _hash(layout) if layout else 0, source, sigma, payload.get("fps", 0.),
        payload["latency_ms"], payload.get("detector_ms", 0.), payload.get("depth_ms", 0.),
        0 if extended else len(detections), len(discs), len(points), 0))
    if extended:
        out.extend(OBJECT_COUNT.pack(len(detections)))
    out.extend(_string(payload["pipeline"]))
    if tag:
        for detection in detections:
            _tag(out, detection)
    else:
        objects = payload.get("objects") or {}
        metric = {t["detection_index"]: t for t in objects.get("targets", ())
                  if objects.get("valid") and t.get("valid") and t.get("observed")
                  and not t.get("predicted") and t["capture_monotonic_us"] == payload["capture_monotonic_us"]}
        for i, detection in enumerate(detections):
            _object(out, detection, metric.get(i), objects.get("selected_track_id"))
    if pose:
        out.extend(_transform(loc["field_to_robot"]))
        out.extend(_transform(loc["field_to_camera"]))
        out.extend(POSE.pack(loc["reprojection_error_px"], loc["ambiguity"], len(ids)))
        for tag_id in ids:
            out.extend(INT.pack(tag_id))
    for disc in discs:
        out.extend(DISC.pack(*disc))
    for point in points:
        robot = point.get("robot_translation_m")
        right, down, forward = point["camera_translation_m"]
        flags = (int(bool(robot)) | (2 if poi.get("selected_name") == point["name"] else 0)
                 | (4 if point.get("calibration_verified") else 0) | (8 if point.get("in_image") else 0))
        out.extend(_string(point["name"]))
        out.extend(POINT.pack(point["tag_id"], -point["tx_deg"], point["ty_deg"],
                              forward, -right, -down, flags))
        if robot:
            out.extend(DISC.pack(*robot))
    if motion:
        out.extend(MOTION.pack(motion["from_us"], *motion["delta"], motion["inliers"],
                               motion["inlier_fraction"], motion["rms_px"]))
    if len(out) > MAX_PACKET_BYTES:
        raise ValueError("camera_v1 packet exceeds transport byte budget")
    return bytes(out)
