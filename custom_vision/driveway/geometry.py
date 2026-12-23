"""Estimate a ball center on a surveyed plane. Never infer obstacle clearance."""

import math

import cv2
import numpy as np
from frc_world_model.fuel_motion import HORIZONS, FuelTracker, Hit, rank

SIZE = (1280, 720)


def center(det):
    if (
        det.get("label") != "fuel"
        or det.get("class_id") != 0
        or det.get("ball_count", 1) != 1
        or det.get("predicted")
        or det.get("temporal_recovery")
        or not 0.25 <= det.get("confidence", 0) <= 1
    ):
        return None
    l, t, r, b = det["bbox_xyxy"]
    if not (0 < l < r < SIZE[0] and 0 < t < b < SIZE[1]):
        return None
    return ((l + r) / 2, (t + b) / 2)


def transform(H, u, v):
    x, y, z = H @ (u, v, 1)
    if not math.isfinite(z) or abs(z) < 1e-8:
        raise ValueError("Projection crosses the horizon")
    return float(x / z), float(y / z)


class Plane:
    """Empirical mapping specific to one fixed-focus camera, mounting and surface."""

    def __init__(self, data, device):
        if (
            data["format"] not in ("fuel-plane-1", "fuel-plane-2")
            or data["device"] != device
            or tuple(data["size"]) != SIZE
        ):
            raise ValueError("Recalibrate for this camera and resolution")
        self.radial = float(data["radial"]) if data["format"] == "fuel-plane-2" else 0.0
        if not -0.5 <= self.radial <= 0.5:
            raise ValueError("Invalid radial correction")
        points = np.array(data["points"], np.float64)
        if (
            points.ndim != 2
            or points.shape[1] != 4
            or len(points) < 9
            or not np.isfinite(points).all()
            or np.any(points[:, :2] <= 0)
            or np.any(points[:, :2] >= SIZE)
            or np.any(points[:, 2] <= 0)
            or np.max(np.abs(points[:, 2:])) > 10
        ):
            raise ValueError(
                "Need six fit and three check marks [u, v, forward_m, left_m]"
            )
        fit = points[:-3]
        for pair in (points[:, :2], points[:, 2:]):
            if len(np.unique(pair, axis=0)) != len(points):
                raise ValueError("Every placement must be distinct")
        self.hull = cv2.convexHull(fit[:, :2].astype(np.float32))
        if (
            cv2.contourArea(self.hull) < 12000
            or cv2.contourArea(cv2.convexHull(fit[:, 2:].astype(np.float32))) < 0.4
        ):
            raise ValueError("Spread marks across near, far, left and right")
        rect = np.array([self.rectify(u, v) for u, v in fit[:, :2]])
        self.H, _ = cv2.findHomography(rect, fit[:, 2:], 0)
        if self.H is None or not np.isfinite(self.H).all():
            raise ValueError("Degenerate survey")
        scale = rect @ self.H[2, :2] + self.H[2, 2]
        if min(scale) * max(scale) <= 0:
            raise ValueError("Survey crosses the horizon")
        # This rig looks forward and is upright. A reversed left/right
        # survey or a backwards near/far axis must fail even with zero RMS.
        u0, v0 = fit[:, :2].mean(axis=0)
        x0, y0 = self.project(u0, v0)
        if (
            self.project(u0 + 1, v0)[1] >= y0
            or self.project(u0, v0 + 1)[0] >= x0
        ):
            raise ValueError(
                "Check survey axes. Robot left is positive, forward is positive"
            )
        residual = []
        for u, v, x, y in points:
            if cv2.pointPolygonTest(self.hull, (float(u), float(v)), False) < 0:
                raise ValueError("Check marks must be inside the measured area")
            residual.append(math.dist((x, y), self.project(u, v)))
        self.check_errors = residual[-3:]
        self.rms = float(np.sqrt(np.mean(np.square(self.check_errors))))
        if max(residual) > 0.12 or self.rms > 0.08:
            raise ValueError(
                f"Survey error too high. Check RMS {self.rms:.3f} m, worst mark {max(residual):.3f} m"
            )
        self.data = data

    def rectify(self, u, v):
        if not self.radial:
            return u, v
        du, dv = u - SIZE[0] / 2, v - SIZE[1] / 2
        scale = 1 - self.radial * (du**2 + dv**2) / (SIZE[0] / 2)**2
        return SIZE[0] / 2 + du / scale, SIZE[1] / 2 + dv / scale

    def project(self, u, v):
        return transform(self.H, *self.rectify(u, v))

    def hit(self, i, det):
        uv = center(det)
        if uv is None:
            return None
        if cv2.pointPolygonTest(self.hull, uv, False) < 0:
            # Quantization jitter at a surveyed corner. Never project outside.
            if self.data["format"] != "fuel-plane-2":
                return None
            corner = min(self.hull[:, 0], key=lambda pt: math.dist(pt, uv))
            if math.dist(corner, uv) > 2:
                return None
            uv = tuple(map(float, corner))
        u, v = uv
        pos = self.project(u, v)
        # Propagate a two-pixel perturbation and held-out spatial residual.
        sigma = math.hypot(
            max(0.008, self.rms),
            math.dist(pos, self.project(u + 2, v)),
            math.dist(pos, self.project(u, v + 2)),
        )
        if sigma > 0.20 or not 0.05 <= pos[0] <= 10:
            return None
        return Hit(*pos, sigma, i)


class Scene:
    def __init__(self, plane, drag=0.65):
        self.plane = plane
        self.tracker = FuelTracker(drag)
        self.epoch = None

    def update(self, t, detections, pose=(0.0, 0.0, 0.0), epoch=0):
        if self.epoch != epoch or pose is None:
            self.tracker.reset()
        self.epoch = epoch
        if self.plane is None or pose is None:
            return {
                "tracks": [],
                "choices": {},
                "reason": "Need calibration"
                if self.plane is None
                else "No synchronized pose",
            }
        x, y, a = pose
        c, s = math.cos(a), math.sin(a)
        hits = []
        for i, d in enumerate(detections):
            hit = self.plane.hit(i, d)
            if hit:
                hits.append(
                    Hit(
                        x + c * hit.x - s * hit.y,
                        y + s * hit.x + c * hit.y,
                        hit.sigma,
                        i,
                    )
                )
        tracks = self.tracker.step(t, hits)
        choices = {str(h): rank(tracks, (x, y), h) for h in HORIZONS}
        return {
            "tracks": tracks,
            "choices": choices,
            "pose": list(pose),
            "reason": None,
        }
