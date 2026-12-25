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
HOLD_TOPIC = "/Kitbot/Practice/MonoLastHoldV1"


_KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
_RIM_CLOSE = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))


def binding(plane):
    data = json.dumps(
        plane.data, sort_keys=True, allow_nan=False, separators=(",", ":")
    ).encode()
    return int.from_bytes(hashlib.sha256(data).digest()[:6], "big")


def _disk_evidence(plane, frame, fuel, other=None):
    """Return the number of observations required and a reason for any rejection."""
    evidence = _fit_disk(plane, frame, fuel, other)
    if evidence[1] == "yellow rim residual":
        # A pale edge touching the ball can corrupt a circular fit.
        required, _ = _fit_disk(plane, frame, fuel, other, retry="saturated")
    elif evidence[1] == "yellow rim shape":
        # Test for an attenuated lower edge in this exposure only.
        required, _ = _fit_disk(plane, frame, fuel, other, retry="shadow")
    else:
        return evidence
    if not required:
        return evidence
    return (4 if other is not None else 1), ""


def _fit_disk(plane, frame, fuel, other, *, retry=None):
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
        return 0, "invalid current image"
    if other is not None and (
        other.get("class_id") != 1
        or other.get("label") != "robot"
        or not 0 <= other.get("confidence", -1) < 0.50
        or other.get("predicted")
        or other.get("temporal_recovery")
        or other.get("ambiguous")
    ):
        return 0, "invalid competing label"
    a, b, c, d = fuel["bbox_xyxy"]
    w, h = c - a, d - b
    u, v = uv
    if not 32 <= w <= 240 or not 0.85 <= w / h <= 1.15:
        return 0, "ball box shape"

    # Inspect the current frame only. A yellow disk must fill the box with
    # a complete rim and the correct diameter on the measured center plane.
    pad = round(w * 0.25)
    l, t = int(a) - pad, int(b) - pad
    right, bottom = int(c) + pad, int(d) + pad
    if l < 0 or t < 0 or right > 1280 or bottom > 720:
        return 0, "clipped crop"
    crop = cv2.medianBlur(frame[t:bottom, l:right], 5)
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (12, 125 if retry == "saturated" else 105, 70), (38, 255, 255))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, _KERNEL)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, _KERNEL)
    measured_area = cv2.countNonZero(mask)
    if retry and w >= 64:
        if retry == "shadow":
            # Only darker yellow within four pixels of the measured mask,
            # below the center. Do not count the extra area toward coverage.
            edge = cv2.inRange(hsv, (9, 88, 70), (38, 255, 135))
            edge[:int(v - t + 0.18 * h)] = 0
            nearby = cv2.dilate(mask, _RIM_CLOSE)
            mask = cv2.bitwise_or(mask, cv2.bitwise_and(edge, nearby))
        # Limit closing to local notches. Synthetic fill cannot count as
        # yellow evidence for the area check below.
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, _RIM_CLOSE)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    shapes = [q for q in contours if cv2.contourArea(q) > 0.04 * w * h]
    if len(shapes) != 1:
        return 0, "yellow contour count"
    contour = shapes[0]
    cx, cy, cw, ch = cv2.boundingRect(contour)
    # A handful of noisy carpet pixels can shift a minimum enclosing circle.
    # Check the entire rim against a circle around the fitted center instead.
    if len(contour) < 5:
        return 0, "incomplete contour"
    (mx, my), _, _ = cv2.fitEllipse(contour)
    distances = np.hypot(contour[:, 0, 0] - mx, contour[:, 0, 1] - my)
    radius = float(np.median(distances))
    if (
        min(cx, cy) <= 0
        or cx + cw >= mask.shape[1]
        or cy + ch >= mask.shape[0]
    ):
        return 0, "clipped rim"
    if not 0.89 <= cw / ch <= 1.12:
        return 0, "yellow rim shape"
    if not 0.85 * w <= cw <= 1.16 * w or not 0 < radius <= w * 0.60:
        return 0, "yellow rim size"
    if math.hypot(mx + l - u, my + t - v) > 0.10 * w:
        return 0, "yellow rim offset"
    if np.mean((distances - radius) ** 2) > (0.065 * radius) ** 2:
        return 0, "yellow rim residual"
    if min(cv2.contourArea(contour), measured_area) < 0.90 * math.pi * radius**2:
        return 0, "yellow rim coverage"
    left_uv, right_uv = (l + mx - radius, t + my), (l + mx + radius, t + my)
    if not (plane.contains(left_uv) and plane.contains(right_uv)):
        return 0, "rim outside survey"
    diameter = math.dist(plane.project(*left_uv), plane.project(*right_uv))
    if not 0.125 <= diameter <= 0.175:
        return 0, "disk diameter"
    if other is None:
        return 1, ""

    # The fitted yellow patch can be smaller than the full ball because
    # of shadows. Verify the disk optically, then compare like with like:
    # both model boxes must cover the same footprint, in both directions.
    x, y, r, s = other.get("bbox_xyxy") or (0, 0, 0, 0)
    if not (0 < x < r < 1280 and 0 < y < s < 720):
        return 0, "competing box bounds"
    px, py = l + mx, t + my
    intersection = max(0, min(c, r) - max(a, x)) * max(0, min(d, s) - max(b, y))
    area = (r - x) * (s - y)
    union = w * h + area - intersection
    if (
        intersection < .75 * w * h or intersection < .65 * area
        or not .78 * w <= r - x <= 1.30 * w
        or not .78 * h <= s - y <= 1.30 * h
    ):
        return 0, "box overlap or size"
    if min(px - x, py - y, r - px, s - py) < .70 * radius:
        return 0, "box misses rim"
    if math.hypot((x + r) / 2 - px, (y + s) / 2 - py) > .18 * w:
        return 0, "box center offset"
    if (
        fuel["confidence"] >= 0.80
        and other["confidence"] < 0.35
        and intersection >= 0.80 * union
        and math.hypot((x + r) / 2 - u, (y + s) / 2 - v) <= 0.06 * w
    ):
        return 1, ""
    # A less exact match needs a centered disk, tight size agreement and
    # repeated direct observations of the same track. Never coast a lost ball.
    if math.hypot(px - u, py - v) > 0.06 * w:
        return 0, "disk off center"
    return 4, ""


class BallEvidence:
    """Verify duplicate labels against individual current disks, never a coasted track."""

    def __init__(self):
        self.last = {}
        self.count = 0
        self.reason = ""

    def update(self, plane, frame, stamp, detections, ids):
        previous, self.last = self.last, {}
        self.count = 0
        self.reason = "unmatched objects"
        if not stamp or not ids or len(set(ids.values())) != len(ids):
            return False
        fuel = {}
        others = []
        for i, d in enumerate(detections):
            if d.get("label") != "fuel":
                if not 0 <= d.get("confidence", -1) < 0.25:
                    others.append(d)
                continue
            hit = plane.hit(i, d)
            if (
                hit is None or i not in ids or d.get("ambiguous")
                or not 0 <= hit.sigma <= uncertainty_limit(hit.x)
                or d.get("confidence", 0) < 0.50
            ):
                self.reason = "invalid ball measurement"
                return False
            fuel[i] = (d, hit)
        if not fuel or len(others) > len(fuel):
            return False

        # No many-to-one or ambiguous matches. An independent object always
        # blocks the entire frame. Uncontested balls use the normal survey gate.
        paired = {}
        for other in others:
            if not 0.25 <= other.get("confidence", -1) < 0.50:
                self.reason = "object in view"
                return False
            matches = []
            for i, (d, _) in fuel.items():
                a, b, c, e = d["bbox_xyxy"]
                x, y, r, s = other.get("bbox_xyxy") or (0, 0, 0, 0)
                if x < (a+c)/2 < r and y < (b+e)/2 < s:
                    matches.append(i)
            if len(matches) != 1 or matches[0] in paired:
                return False
            paired[matches[0]] = other

        verified = {}
        waiting = False
        for i, (d, hit) in fuel.items():
            track = ids[i]
            required, rejection = _disk_evidence(plane, frame, d, paired.get(i))
            if not required:
                if i in paired:
                    self.reason = rejection
                    return False
                continue
            prior = previous.get(track)
            count = 1
            if (prior and 0 < stamp - prior[0] <= 120_000
                    and math.hypot(hit.x - prior[1].x, hit.y - prior[1].y) <= 0.04):
                count = min(4, prior[2] + 1)
            verified[track] = (stamp, hit, count)
            if count < required:
                self.count = min(self.count or count, count)
                waiting = True
        self.last = verified
        if waiting:
            self.reason = f"confirming disk {self.count}/4"
            return False
        self.reason = ""
        return True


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
                )[0] == 1
            if not resolved:
                return []
            continue
        hit = plane.hit(i, d)
        if (
            hit is None
            or d.get("ambiguous")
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
        self.last_hold = self.nt.getStringTopic(HOLD_TOPIC).publish()
        self.in_hold = False
        self.plane = plane
        self.evidence = BallEvidence()
        self.boot = secrets.randbelow(2**46) + 1
        print("Practice survey revision", binding(plane), flush=True)

    def send(self, us, dets, tracks, frame):
        stamp = self.clock.capture_server_us(self.nt, us)
        self.last_packet = []
        status = self._publish(us, stamp, dets, tracks, frame)
        # Record only the first cause in a burst. Reconfirmation must not
        # overwrite the original cause between dashboard refreshes.
        held = status != "Mono observations"
        if held and not self.in_hold:
            self.last_hold.set(f"{self.boot} | {stamp or 0} | {status}")
        self.in_hold = held
        return status

    def _publish(self, us, stamp, dets, tracks, frame):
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
        self.last_packet = row
        if row:
            return "Mono observations" if len(row) > 3 else "Mono · no target"
        if not stamp:
            return "Mono held · clock"
        if any(d.get("label") != "fuel" for d in dets):
            return "Mono held · " + (self.evidence.reason or "conflicting objects")
        return "Mono held · invalid ball measurement"

    def close(self):
        self.pub.set([])
        self.nt.flush()
        self.pub.close()
        self.last_hold.close()
        self.nt.stopClient()
