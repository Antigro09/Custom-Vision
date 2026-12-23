"""Preview-only drawing; never rotate raw processing/calibration coordinates."""

from __future__ import annotations

import cv2
import numpy as np

from .calibration import validate_calibration


def preview_size(frame, defaults, overrides):
    """Unrotated preview dimensions. The dashboard rotates just before encoding."""
    height, width = frame.shape[:2]
    angle = overrides.get("rotation_deg", defaults.get("rotation_deg", 0))
    limit = min(1920, max(160, int(overrides.get("stream_width", defaults.get("stream_width", 640)))))
    if angle in (90, 270):
        return (max(1, round(width*limit/height)), limit) if height > limit else (width, height)
    return (limit, max(1, round(height*limit/width))) if width > limit else (width, height)


def annotate(frame: np.ndarray, detections: list[dict], calibration: dict | None = None,
             tag_size_m: float = .1651, objects: dict | None = None,
             *, poi: dict | None = None, box_depth_ratio: float = .5,
             output_size: tuple[int, int] | None = None) -> np.ndarray:
    """Copy a captured frame and draw tag poses or object target overlays.

    Call this in the preview worker after publication, only at preview FPS.
    The box projects toward the observer from the tag's visible face. The raw
    pose frame's +Z points into the tag, so box height is negative raw Z.
    """
    height, width = frame.shape[:2]
    # Downsize first, then draw legible labels and boxes. Projection still
    # uses full-resolution intrinsics and distortion. Never draw on capture.
    size = output_size or (width, height)
    scaled = size != (width, height)
    result = cv2.resize(frame, size, interpolation=cv2.INTER_AREA) if scaled else frame
    if result.ndim == 2:
        result = cv2.cvtColor(result, cv2.COLOR_GRAY2BGR)
    elif not scaled:
        result = result.copy()
    scale = np.array((size[0]/width, size[1]/height))
    def points(p):
        return (p + .5)*scale - .5 if scaled else p
    matrix, distortion = None, None
    if calibration is not None:
        checked = validate_calibration(calibration)
        if (width, height) == (checked["width"], checked["height"]):
            matrix, distortion = np.array(checked["camera_matrix"]), np.array(checked["dist_coeffs"])
    if not np.isfinite(box_depth_ratio) or not .1 <= box_depth_ratio <= 2.:
        raise ValueError("box_depth_ratio must be in [0.1, 2]")
    if not detections and not poi:
        return result
    # Object-only previews never need tag projections.
    if detections and "bbox_xyxy" in detections[0] and not poi and all(
            "corners" not in d for d in detections):
        _draw_objects(result, detections, objects, scale, output_size is not None)
        return result
    half = tag_size_m / 2
    square = np.array([[-half, half, 0.], [half, half, 0.], [half, -half, 0.], [-half, -half, 0.]])
    cube = np.vstack((square, square + [0., 0., -tag_size_m * box_depth_ratio]))
    axes = np.array([[0., 0., 0.], [0., 0., -tag_size_m / 2],
                     [-tag_size_m / 2, 0., 0.], [0., tag_size_m / 2, 0.]])
    for detection in detections:
        corners = np.asarray(detection.get("corners", []), dtype=np.float64)
        if corners.shape != (4, 2) or not np.isfinite(corners).all():
            continue
        polygon = np.clip(np.rint(points(corners)), -1e6, 1e6).astype(np.int32)
        cv2.polylines(result, [polygon], True, (80, 220, 80), 2, cv2.LINE_AA)
        center = np.rint(points(np.asarray(detection.get("center", corners.mean(axis=0))))).astype(int)
        label = f"ID {detection['id']}"
        if detection.get("pose_ambiguous"):
            label += " ambiguous"
        elif detection.get("distance_m") is not None:
            label += f" {detection['distance_m']:.2f}m"
        if output_size:
            # Keep text off the tag and the pose axes when space permits.
            font = cv2.FONT_HERSHEY_SIMPLEX
            (tw, th), base = cv2.getTextSize(label, font, .46, 1)
            x, y = int(polygon[:, 0].max()) + 7, int(polygon[:, 1].min())
            if x + tw + 12 > size[0]:
                x = int(polygon[:, 0].min()) - tw - 19
            x = max(0, min(x, size[0] - tw - 12))
            y = max(0, min(y, size[1] - th - base - 10))
            cv2.rectangle(result, (x, y), (x+tw+12, y+th+base+10), (31, 27, 19), -1)
            cv2.putText(result, label, (x+6, y+th+5), font, .46, (230, 255, 229), 1, cv2.LINE_AA)
        else:
            cv2.putText(result, label, (int(center[0]) + 5, int(center[1]) - 5),
                        cv2.FONT_HERSHEY_SIMPLEX, .45, (40, 240, 240), 1, cv2.LINE_AA)
        if matrix is None or not detection.get("pose_valid"):
            continue
        try:
            rvec, tvec = np.asarray(detection["rvec_rad"]), np.asarray(detection["tvec_m"])
            rotation = cv2.Rodrigues(rvec)[0]
            if np.any(((rotation @ cube.T).T + tvec.reshape(3))[:, 2] <= 0):
                continue
            projected = cv2.projectPoints(np.vstack((cube, axes)), rvec, tvec, matrix, distortion)[0].reshape(-1, 2)
            if not np.isfinite(projected).all():
                continue
            projected = np.clip(np.rint(points(projected)), -1e6, 1e6).astype(np.int32)
            cv2.polylines(result, [projected[4:8]], True, (255, 180, 20), 2, cv2.LINE_AA)
            for index in range(4):
                cv2.line(result, tuple(projected[index]), tuple(projected[index + 4]),
                         (255, 180, 20), 1, cv2.LINE_AA)
            for index, color in enumerate(((0, 0, 255), (0, 255, 0), (255, 0, 0)), 9):
                cv2.line(result, tuple(projected[8]), tuple(projected[index]), color, 2, cv2.LINE_AA)
        except (KeyError, ValueError, cv2.error):
            continue
    if matrix is not None and poi:
        for target in poi.get("targets", []):
            if not target.get("geometry_valid") or not target.get("in_image"):
                continue
            pixel = np.asarray(target.get("pixel"), dtype=float)
            if pixel.shape != (2,) or not np.isfinite(pixel).all():
                continue
            x, y = np.rint(pixel).astype(int)
            if not (0 <= x < width and 0 <= y < height):
                continue
            x, y = np.rint(points(pixel)).astype(int)
            color = (200, 80, 255) if target.get("valid") else (0, 180, 255)
            cv2.drawMarker(result, (x, y), color, cv2.MARKER_CROSS, 22, 2, cv2.LINE_AA)
            label = f"POI {target.get('name', '')}" + ("" if target.get("valid") else " PREVIEW ONLY")
            cv2.putText(result, label, (x + 12, max(15, y - 10)), cv2.FONT_HERSHEY_SIMPLEX,
                        .45, color, 1, cv2.LINE_AA)
    if any("bbox_xyxy" in d for d in detections):
        _draw_objects(result, detections, objects, scale, output_size is not None)
    return result


def _draw_objects(result, detections, objects, scale, preview):
    """Scale boxes once. Batch untracked FUEL singletons into one drawing call."""
    objects = objects or {}
    targets = {target.get("detection_index"): target for target in objects.get("targets", [])}
    plain = []
    if preview and not targets:
        plain = [d for d in detections if d.get("label") == "fuel"
                 and d.get("ball_count", 1) == 1 and not d.get("segmentation") and not d.get("oak_depth")
                 and not (d.get("robot_relative") or {}).get("valid")
                 and (d.get("robot_relative") or {}).get("track_id") is None]
    if plain:
        try:
            coords = np.asarray([d["bbox_xyxy"] for d in plain], dtype=np.float64)
            if coords.shape != (len(plain), 4):
                raise ValueError("Invalid FUEL box")
            valid = np.isfinite(coords).all(axis=1) & (coords[:, 2:] > coords[:, :2]).all(axis=1)
            coords = np.clip(np.rint(coords[valid] * np.tile(scale, 2)), -1e6, 1e6).astype(np.int32)
            polygons = coords[:, (0,1,2,1,2,3,0,3)].reshape(-1,4,2).copy()
            if len(polygons):
                cv2.polylines(result, list(polygons), True, (255, 184, 58), 2, cv2.LINE_AA)
            if len(plain) == len(detections):
                return
        except (KeyError, TypeError, ValueError, cv2.error):
            plain = []  # Let the per-object checks handle malformed input.
    drawn = {id(d) for d in plain}
    box_scale = np.tile(scale, 2)
    for index, detection in enumerate(detections):
        if id(detection) in drawn:
            continue
        try:
            box = np.asarray(detection.get("bbox_xyxy", []), dtype=np.float64)
            if box.shape != (4,) or not np.isfinite(box).all() or np.any(box[2:] <= box[:2]):
                continue
            target = detection.get("robot_relative") or targets.get(index, {})
            track_id = target.get("track_id")
            selected = (objects.get("valid") is True and target.get("valid") is True
                        and track_id is not None and track_id == objects.get("selected_track_id"))
            count = detection.get("ball_count", 1)
            color = (80, 235, 130) if selected else (255, 180, 60)
            if count > 1:
                color = (145, 233, 77)
            box_pixels = np.clip(np.rint(box * box_scale), -1e6, 1e6).astype(np.int32)
            cv2.rectangle(result, tuple(box_pixels[:2]), tuple(box_pixels[2:]),
                          color, 3 if selected or count > 1 else 2, cv2.LINE_AA)
            segmentation = detection.get("segmentation") or {}
            contour = np.asarray(segmentation.get("contour_px", []), dtype=np.float64)
            if contour.ndim == 2 and contour.shape[1:] == (2,) and len(contour) >= 3 and np.isfinite(contour).all():
                pixels = np.clip(np.rint(contour * scale), -1e6, 1e6).astype(np.int32)
                cv2.polylines(result, [pixels], True, color, 1, cv2.LINE_AA)
            label = str(detection.get("label", "object"))[:80]
            if track_id is not None:
                label += f" #{track_id}"
            distance = target.get("range_xy_m")
            if objects.get("valid") is True and target.get("valid") is True and isinstance(distance, (int, float)) and np.isfinite(distance):
                label += f" {distance:.2f}m"
            elif (depth := detection.get("oak_depth", {}).get("optical_depth_m")) is not None:
                label += f" Z {depth:.2f}m"
            if selected:
                label += " selected"
            x = max(0, min(result.shape[1] - 1, int(box_pixels[0])))
            y = max(14, min(result.shape[0] - 1, int(box_pixels[1]) - 6))
            if count > 1:
                text = f"FUEL x {count}"
                font = cv2.FONT_HERSHEY_SIMPLEX
                size = min(.86, max(.46, result.shape[1] / 1520))
                thickness = 1 if size < .58 else 2
                (tw, th), base = cv2.getTextSize(text, font, size, thickness)
                x = max(0, min(x, result.shape[1] - tw - 18))
                y = max(th + base + 10, int(box_pixels[1]))
                cv2.rectangle(result, (x, y-th-base-10), (x+tw+18, y), color, -1)
                cv2.putText(result, text, (x+9, y-base-5), font, size, (15, 28, 18), thickness, cv2.LINE_AA)
            else:
                cv2.putText(result, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX, .45,
                            color, 1, cv2.LINE_AA)
        except (TypeError, ValueError, cv2.error):
            continue
