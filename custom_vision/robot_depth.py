"""Associate current-frame detections with existing calibrated stereo returns."""

import math

from .robot_tracks import ROBOT_OUTPUT_MIN, overlap

FRAME = "robot_relative_at_capture_wpilib_nwu"


def attach_faces(detections, regions):
    """Only accept unique matches in both directions. Never infer depth from box size."""
    robots = [d for d in detections if d.get("label") == "robot"]
    choices = []
    for d in robots:
        d.pop("robot_observation", None)
        box = d["bbox_xyxy"]
        choices.append(
            [i for i, r in enumerate(regions) if overlap(box, r["bbox_xyxy"]) >= 0.20]
        )
    for d, candidates in zip(robots, choices):
        if (
            len(candidates) != 1
            or d.get("temporal_recovery") is not False
            or type(d.get("robot_track_id")) is not int
            or d["robot_track_id"] <= 0
            or not ROBOT_OUTPUT_MIN <= d["confidence"] <= 1
        ):
            continue
        i = candidates[0]
        if sum(i in other for other in choices) != 1:
            continue
        r = regions[i]
        box = r["bbox_xyxy"]
        a, b, c, e = d["bbox_xyxy"]
        if (
            not a <= (box[0] + box[2]) / 2 <= c
            or not b <= (box[1] + box[3]) / 2 <= e
            or overlap(d["bbox_xyxy"], box) < 0.32
            or r["frame"] != FRAME
        ):
            continue
        x, y = r["face_xy_m"]
        radius = r["radius_m"]
        if (
            not all(map(math.isfinite, (x, y, radius)))
            or x <= 0
            or math.hypot(x, y) > 15
            or not 0.16 <= radius <= 1.6
        ):
            continue
        d["robot_observation"] = {
            "frame": FRAME,
            "face_xy_m": [x, y],
            "radius_m": radius,
            "source": "stereo_face_v1",
        }
