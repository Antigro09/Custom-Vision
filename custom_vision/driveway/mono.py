"""Temporary practice observations. No actuator requests or depth clearance."""

import hashlib
import json
import math
import secrets
import time

import cv2
import numpy as np

from custom_vision.nt_clock import NtClockAdapter

TOPIC = "/Kitbot/Practice/MonoV1"


_KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))


def binding(plane):
    data = json.dumps(
        plane.data, sort_keys=True, allow_nan=False, separators=(",", ":")
    ).encode()
    return int.from_bytes(hashlib.sha256(data).digest()[:6], "big")


def _disk_evidence(plane, frame, fuel, other=None):
    """Return required observations (0 means reject) using this frame's yellow rim."""
    from .geometry import center

    uv = center(fuel)
    if (
        frame is None
        or frame.shape != (720, 1280, 3)
        or uv is None
        or fuel.get("ambiguous")
        or fuel["confidence"] < 0.50
        or not plane.contains(uv)
    ):
        return 0
    if other is not None and (
        other.get("class_id") != 1
        or other.get("label") != "robot"
        or not 0 <= other.get("confidence", -1) < 0.50
        or other.get("predicted")
        or other.get("temporal_recovery")
        or other.get("ambiguous")
    ):
        return 0
    a, b, c, d = fuel["bbox_xyxy"]
    w, h = c - a, d - b
    u, v = uv
    if not 32 <= w <= 240 or not 0.85 <= w / h <= 1.15:
        return 0

    # Inspect the current frame only. A yellow disk must fill the box with
    # a complete rim and the correct diameter on the measured center plane.
    pad = round(w * 0.25)
    l, t = int(a) - pad, int(b) - pad
    right, bottom = int(c) + pad, int(d) + pad
    if l < 0 or t < 0 or right > 1280 or bottom > 720:
        return 0
    crop = cv2.medianBlur(frame[t:bottom, l:right], 5)
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (12, 105, 70), (38, 255, 255))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, _KERNEL)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, _KERNEL)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    shapes = [q for q in contours if cv2.contourArea(q) > 0.04 * w * h]
    if len(shapes) != 1:
        return 0
    contour = shapes[0]
    cx, cy, cw, ch = cv2.boundingRect(contour)
    # A handful of noisy carpet pixels can shift a minimum enclosing circle.
    # Check the entire rim against a circle around the fitted center instead.
    if len(contour) < 5:
        return 0
    (mx, my), _, _ = cv2.fitEllipse(contour)
    distances = np.hypot(contour[:, 0, 0] - mx, contour[:, 0, 1] - my)
    radius = float(np.median(distances))
    if (
        min(cx, cy) <= 0
        or cx + cw >= mask.shape[1]
        or cy + ch >= mask.shape[0]
        or not 0.89 <= cw / ch <= 1.12
        or not 0.85 * w <= cw <= 1.16 * w
        or math.hypot(mx + l - u, my + t - v) > 0.10 * w
        or not 0 < radius <= w * 0.60
        or np.mean((distances - radius) ** 2) > (0.065 * radius) ** 2
        or cv2.contourArea(contour) < 0.90 * math.pi * radius**2
        or cv2.countNonZero(mask) < 0.90 * math.pi * radius**2
    ):
        return 0
    left_uv, right_uv = (l + mx - radius, t + my), (l + mx + radius, t + my)
    if not (plane.contains(left_uv) and plane.contains(right_uv)):
        return 0
    diameter = math.dist(plane.project(*left_uv), plane.project(*right_uv))
    if not 0.125 <= diameter <= 0.175:
        return 0
    if other is None:
        return 1

    # A second anchor must describe this disk. Compare each edge with the
    # measured rim instead of deciding solely from jitter between two boxes.
    x, y, r, s = other.get("bbox_xyxy") or (0, 0, 0, 0)
    if not (0 < x < r < 1280 and 0 < y < s < 720):
        return 0
    px, py = l + mx, t + my
    spans = (px - x, py - y, r - px, s - py)
    if min(spans) < 0.70 * radius or max(spans) > 1.40 * radius:
        return 0
    intersection = max(0, min(c, r) - max(a, x)) * max(0, min(d, s) - max(b, y))
    union = w * h + (r - x) * (s - y) - intersection
    if (
        fuel["confidence"] >= 0.80
        and other["confidence"] < 0.35
        and intersection >= 0.80 * union
        and math.hypot((x + r) / 2 - u, (y + s) / 2 - v) <= 0.06 * w
    ):
        return 1
    # A less exact match needs a centered disk, tight size agreement and
    # repeated direct observations of the same track. Never coast a lost ball.
    if (
        math.hypot(px - u, py - v) > 0.06 * w
        or not 1.65 * radius <= r - x <= 2.45 * radius
        or not 1.65 * radius <= s - y <= 2.45 * radius
    ):
        return 0
    return 4


class BallEvidence:
    """Count consecutive verified frames, never substitute a previous observation."""

    def __init__(self):
        self.last = None
        self.count = 0

    def update(self, plane, frame, stamp, detections, ids):
        previous, count = self.last, self.count
        self.last = None
        self.count = 0
        if not stamp or len(detections) not in (1, 2) or len(ids) != 1:
            return False
        i, track = next(iter(ids.items()))
        if not 0 <= i < len(detections):
            return False
        fuel = detections[i]
        hit = plane.hit(i, fuel)
        if hit is None or not 0 <= hit.sigma <= uncertainty_limit(hit.x):
            return False
        if fuel.get("ambiguous") or fuel.get("confidence", 0) < 0.50:
            return False
        continuous = (
            previous
            and previous[1] == track
            and 0 < stamp - previous[0] <= 120_000
            and math.hypot(hit.x - previous[2].x, hit.y - previous[2].y) <= 0.04
        )
        other = detections[1 - i] if len(detections) == 2 else None
        required = _disk_evidence(plane, frame, fuel, other)
        if not required:
            return False
        self.last = (stamp, track, hit)
        self.count = min(count + 1, 4) if continuous else 1
        return self.count >= required


def uncertainty_limit(forward_m):
    """Keep the tight near-stop budget and the far cap without a step at 1.85 m."""
    # Interpolate from the surveyed 1.35 m check point to the far budget.
    return 0.060 + 0.030 * min(1.0, max(0.0, (forward_m - 1.35) / 0.50))


def packet(plane, boot, stamp, detections, tracks, frame=None, evidence=None):
    ids = {r["index"]: r["id"] for r in tracks if r["index"] is not None}
    resolved = (
        evidence.update(plane, frame, stamp, detections, ids) if evidence else None
    )
    if not stamp:
        return []
    row = [binding(plane), boot, stamp]
    for i, d in enumerate(detections):
        if d.get("label") != "fuel":
            if 0 <= d.get("confidence", -1) < 0.25:
                continue
            if resolved is None:
                resolved = len(detections) == 2 and _disk_evidence(
                    plane, frame, detections[1 - i], d
                ) == 1
            if not resolved:
                return []
            continue
        hit = plane.hit(i, d)
        if (
            hit is None
            or i not in ids
            or not 0 <= hit.sigma <= uncertainty_limit(hit.x)
            or d["confidence"] < 0.50
        ):
            return []
        row.extend([ids[i], hit.x, hit.y])
    return row


class Sender:
    def __init__(self, plane):
        import ntcore

        self.clock = NtClockAdapter(ntcore)
        self.nt = ntcore.NetworkTableInstance.create()
        self.nt.startClient4("1086-mono-practice")
        self.nt.setServerTeam(1086)
        self.pub = self.nt.getDoubleArrayTopic(TOPIC).publish(
            ntcore.PubSubOptions(periodic=0.01, sendAll=True, keepDuplicates=True)
        )
        self.plane = plane
        self.evidence = BallEvidence()
        self.boot = secrets.randbelow(2**46) + 1
        print("Practice survey revision", binding(plane), flush=True)

    def send(self, us, dets, tracks, frame):
        stamp = self.clock.capture_server_us(self.nt, us)
        row = packet(self.plane, self.boot, stamp, dets, tracks, frame, self.evidence)
        # The practice NT clock can lead the controller by several ms.
        # Budget from capture, never alter the stamp or delay a negative result.
        if len(row) > 3:
            remaining_us = us + 20_000 - time.monotonic_ns() // 1000
            if 0 < remaining_us <= 20_000:
                time.sleep(remaining_us / 1e6)
            if (not self.nt.isConnected() or remaining_us > 20_000
                    or time.monotonic_ns() // 1000 - us >= 120_000):
                self.pub.set([])
                return "Mono held · stale or disconnected"
        self.pub.set(row)
        if row:
            return "Mono observations" if len(row) > 3 else "Mono · no target"
        if not stamp:
            return "Mono held · clock"
        if any(d.get("label") != "fuel" for d in dets):
            if 0 < self.evidence.count < 4:
                return f"Mono held · confirming disk {self.evidence.count}/4"
            return "Mono held · conflicting objects"
        return "Mono held · invalid ball measurement"

    def close(self):
        self.pub.set([])
        self.nt.flush()
        self.pub.close()
        self.nt.stopClient()
