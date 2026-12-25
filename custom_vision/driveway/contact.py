"""Independent, stationary centerline contact check for an intake-less base."""

import math

import cv2
import numpy as np


def outline(frame):
    """Fit the visible arc, discarding the artificial edge along the image border."""
    if frame.shape != (720, 1280, 3):
        return None
    hsv = cv2.cvtColor(frame[360:], cv2.COLOR_BGR2HSV)
    # Auto white balance can push the beige carpet into the low-saturation mask.
    return _fit_arc(hsv, 70) or _fit_arc(hsv, 100)


def _fit_arc(hsv, saturation):
    mask = cv2.inRange(hsv, (12, saturation, 60), (38, 255, 255))
    mask = cv2.morphologyEx(
        mask, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
    )
    shapes = []
    for c in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]:
        x, y, w, h = cv2.boundingRect(c)
        if w < 130 or h < 90 or cv2.contourArea(c) < 9000:
            continue
        if x == 0 or y == 0 or x + w >= 1280:
            return None
        pts = c[:, 0, :].astype(float)
        # Only the upper rim is clear of the robot and the ball's shadow.
        xs = np.arange(x, x + w)
        ys = np.full(w, 360.0)
        np.minimum.at(ys, pts[:, 0].astype(int) - x, pts[:, 1])
        top = ys < y + 0.45 * w
        pts = np.column_stack((xs[top], ys[top]))
        if len(pts) < 0.87 * w:
            return None
        a, b = pts.T
        u, v, k = np.linalg.lstsq(
            np.c_[2 * a, 2 * b, np.ones(len(a))], a * a + b * b, rcond=None
        )[0]
        r = math.sqrt(max(0, u * u + v * v + k))
        if (
            not 76 <= r <= 126
            or np.std(np.hypot(a - u, b - v)) > 7
            or abs(w - 2 * r) > 16
            or h < r
        ):
            return None
        shapes.append((float(u), float(v + 360), float(r)))
    return shapes[0] if len(shapes) == 1 else None


class Touch:
    """Optical estimate only. Never published as a motion target or a depth guard."""

    def __init__(self, reference):
        self.u, self.v, self.r = reference
        if not (120 < self.u < 1160 and 540 < self.v < 720 and 76 <= self.r <= 126):
            raise ValueError("Invalid contact calibration")
        self.count = 0
        self.visited = False
        self.ignored = set()
        self.reset_camera()

    def reset_camera(self):
        """A new Scene starts a new track ID namespace. Preserve the session total."""
        self.ignored.clear()
        self.armed = False
        self.near = self.away = 0
        self.last = self.last_valid = self.away_since = None

    def update(self, t, arc):
        # Count only a release -> approach -> sustained contact transition.
        # A lost contour interrupts the streak, but can never act as a release.
        if self.last is not None and t <= self.last:
            self.reset_camera()
        if self.last is not None and t - self.last >= 0.2:
            self.near = self.away = 0
        self.last = t
        if self.last_valid is None or t - self.last_valid > 1.5:
            self.armed = False

        if arc and abs(arc[0] - self.u) < 40:
            self.last_valid = t
            _, y, r = arc
            # Check both center and top rim. A radius wobble alone can shift
            # the fitted center even while a clipped ball stays against the rail.
            rim = y - r
            reference = self.v - self.r
            touch = y >= self.v - 5 and abs(r - self.r) < 9 and rim >= reference - 10
            away = y < self.v - 20 and rim < reference - 15
            if away and not self.away:
                self.away_since = t
            self.away = self.away + 1 if away else 0
            self.near = self.near + 1 if touch else 0
            if self.away >= 3 and (not self.count or t - self.away_since >= 0.25):
                self.armed = True
            if self.near >= 3 and self.armed:
                self.count += 1
                self.armed = False
        else:
            self.near = self.away = 0

        if self.armed:
            state = "Ready for contact" if self.last_valid == t else "Briefly obscured"
        elif self.count:
            state = "Counted · move away to reset"
        elif self.near >= 3:
            state = "At edge · move away to start"
        else:
            state = "Waiting for a clear gap"
        return {
            "arc": arc,
            "state": state,
            "count": self.count,
            "armed": self.armed,
            "latched": bool(self.count and not self.armed),
            "contact": self.near >= 3,
        }

    def review(self, t, arc, scene):
        """Drop visited balls from stationary rankings while keeping all boxes visible."""
        from frc_world_model.fuel_motion import HORIZONS, rank

        old = self.count
        state = self.update(t, arc)
        tracks = scene["tracks"]
        if self.count > old:
            self.visited = True
        if self.visited:
            for tr in tracks:
                if (
                    tr["index"] is not None
                    and math.hypot(tr["x"] - 0.4179, tr["y"]) <= 0.30
                ):
                    self.ignored.add(tr["id"])
            remaining = [tr for tr in tracks if tr["id"] not in self.ignored]
            scene["choices"] = {str(h): rank(remaining, (0, 0), h) for h in HORIZONS}
        state["skipped"] = sorted(self.ignored)
        return state
