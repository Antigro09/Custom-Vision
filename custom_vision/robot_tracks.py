"""Short-lived, per-camera robot association. Never publish coasted boxes."""

import math
from dataclasses import dataclass

# Publication floor. Lower scores can support internal association only.
ROBOT_OUTPUT_MIN = 0.50
STRONG = 0.25
ROBOT_MIN = 0.235
IMMEDIATE = 0.28
CONFIRMED = 0.40
WEAK = 0.18
HORIZON = 0.100


def validate_tracking(settings):
    enabled = settings.get("temporal_robots", False)
    if type(enabled) is not bool:
        raise ValueError("temporal_robots must be boolean")
    if enabled and not (
        settings.get("backend") in ("tensorrt", "opencv_onnx")
        and settings.get("labels") == ["fuel", "robot"]
        and settings.get("input_size") in (512, [512, 512])
        and settings.get("task", "detect") == "detect"
        and settings.get("output_format", "yolov8_raw") == "yolov8_raw"
        and settings.get("confidence_threshold") == STRONG
        and settings.get("iou_threshold", 0.45) == 0.45
        and settings.get("allowed_class_ids") is None
    ):
        raise ValueError(
            "temporal_robots needs 512 raw [fuel, robot] detection at 0.25 confidence and 0.45 IoU"
        )
    return enabled


def overlap(a, b):
    w = min(a[2], b[2]) - max(a[0], b[0])
    h = min(a[3], b[3]) - max(a[1], b[1])
    if w <= 0 or h <= 0:
        return 0.0
    return (
        w * h / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - w * h)
    )


def nested(a, b):
    """Nearly contained proposals sharing a bumper edge."""
    x, y, r, t = a
    u, v, s, k = b
    w, h, p, q = r - x, t - y, s - u, k - v
    intersection = max(0, min(r, s) - max(x, u)) * max(0, min(t, k) - max(y, v))
    return (
        intersection > 0.87 * min(w * h, p * q)
        and abs(t - k) < 0.12 * max(h, q)
        and abs((x + r) - (u + s)) < 0.60 * max(w, p)
    )


def prepare(hits, weak, size):
    """Spatial control. Preserve FUEL, suppress competing anchors and fuse duplicates."""
    from .objects import _detection

    kept = []
    boxes = []
    for det in sorted(
        (
            h
            for h in (*hits, *weak)
            if h["label"] == "robot" and h["confidence"] >= ROBOT_MIN
        ),
        key=lambda h: -h["confidence"],
    ):
        box = det["bbox_xyxy"]
        if any(overlap(box, b) > 0.45 for b in boxes):
            continue
        boxes.append(box)
        for i, other in enumerate(kept):
            if nested(box, other["bbox_xyxy"]):
                fused = [(a + b) / 2 for a, b in zip(box, other["bbox_xyxy"])]
                kept[i] = _detection(1, "robot", other["confidence"], fused, *size)
                break
        else:
            kept.append(det)
    return [h for h in hits if h["label"] != "robot"] + kept


@dataclass
class _Track:
    box: tuple
    time: float
    strong: float
    confirmed: float
    observations: int = 1
    dx: float = 0.0
    dy: float = 0.0

    def predict(self, now):
        x, y, r, b = self.box
        dt = now - self.time
        return (x + self.dx * dt, y + self.dy * dt, r + self.dx * dt, b + self.dy * dt)

    def advance(self, box, now, strong, confidence):
        x, y, r, b = self.box
        dt = max(0.01, now - self.time)
        dx = (box[0] + box[2] - x - r) * 0.5 / dt
        dy = (box[1] + box[3] - y - b) * 0.5 / dt
        return _Track(
            box,
            now,
            now if strong else self.strong,
            now if confidence >= CONFIRMED else self.confirmed,
            self.observations + int(strong),
            0.4 * self.dx + 0.6 * dx,
            0.4 * self.dy + 0.6 * dy,
        )


class RobotTracks:
    def __init__(self):
        self._serial = 0
        self.reset()

    def reset(self):
        self._active = {}
        self._last = None
        self._size = None

    def weak_candidates(self, raw, transform):
        # Called inside the TensorRT decoder lock. No shared buffers escape it.
        # Select only robot-winning rows below the normal threshold. No second
        # inference or change to the normal FUEL decode, NMS or clustering.
        if getattr(raw, "ndim", 0) != 3 or raw.shape[:2] != (1, 6):
            return []
        from .objects import decode_yolo_output

        rows = raw[0]
        mask = (rows[5] >= WEAK) & (rows[5] < STRONG) & (rows[5] > rows[4])
        if not mask.any():
            return []
        return decode_yolo_output(
            raw[:, :, mask], ["fuel", "robot"], transform, WEAK, 0.45
        )

    def update(self, hits, weak, captured, size):
        """Associate strong detections first. A weak match never extends the deadline."""
        if not math.isfinite(captured):
            self.reset()
            raise ValueError("Finite capture time required")
        if self._size != size or self._last is None or captured <= self._last:
            self.reset()
        cold = self._last is None or captured - self._last > HORIZON
        self._last, self._size = captured, size
        active = {
            k: t
            for k, t in self._active.items()
            if captured - t.strong <= HORIZON + 1e-9
        }
        available = {k: t.predict(captured) for k, t in active.items()}
        accepted = []
        hits = prepare(hits, weak, size)
        result = []
        for candidates, strong in ((hits, True), (weak, False)):
            for det in sorted(
                (h for h in candidates if h["label"] == "robot"),
                key=lambda h: -h["confidence"],
            ):
                box = tuple(det["bbox_xyxy"])
                if not strong and (
                    not WEAK <= det["confidence"] < ROBOT_MIN
                    or min(
                        box[0] / size[0],
                        box[1] / size[1],
                        1 - box[2] / size[0],
                        1 - box[3] / size[1],
                    )
                    < 0.02
                    or any(
                        overlap(box, other) > 0.45 or nested(box, other)
                        for other in accepted
                    )
                ):
                    continue
                score, key = max(
                    (
                        (overlap(box, p), k)
                        for k, p in available.items()
                        if strong
                        or (
                            active[k].observations >= 2
                            and captured - active[k].confirmed <= HORIZON + 1e-9
                        )
                    ),
                    default=(0, None),
                )
                if score >= (0.24 if strong else 0.52):
                    del available[key]
                    active[key] = active[key].advance(
                        box, captured, strong, det["confidence"]
                    )
                elif strong:
                    self._serial += 1
                    key = self._serial
                    active[key] = _Track(
                        box,
                        captured,
                        captured,
                        captured if det["confidence"] >= CONFIRMED else -math.inf,
                    )
                    # Only defer marginal new arrivals in a continuous stream.
                    if not cold and det["confidence"] < IMMEDIATE:
                        continue
                else:
                    continue
                # Separate namespace from the metric pickup tracker.
                result.append(
                    dict(det, robot_track_id=key, temporal_recovery=not strong)
                )
                accepted.append(box)
        self._active = active
        return [h for h in hits if h["label"] != "robot"] + result
