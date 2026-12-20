"""Sparse, camera-only relative motion on the existing rectified depth buffers.

One previous grayscale image and at most 224 stereo landmarks. No map, labels,
network, background backlog or field coordinates. A failure breaks the chain.
"""
import math
import time

import cv2
import numpy as np


class StereoMotion:
    _flow = dict(winSize=(15, 15), maxLevel=2,
                 criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 15, .03))
    _minimum = 18

    def __init__(self, cfg, size, camera_to_robot, origin):
        calibration = cfg["calibration_data"]
        self.k = np.array(calibration["camera_matrix"], np.float64)
        for i, key in enumerate(("width", "height")):
            scale = size[i] / calibration[key]
            self.k[i, i] *= scale
            self.k[i, 2] = (self.k[i, 2] + .5) * scale - .5
        self.f = self.k.diagonal()[:2]
        self.center = self.k[:2, 2]
        self.rotation = camera_to_robot
        self.origin = origin
        stereo = cfg["camera"]["stereo"]
        self.fb = self.f[0] * stereo["baseline_m"]
        self.dmin = max(2.0, self.fb / stereo["max_depth_m"])
        self.dmax = self.fb / max(.45, stereo["min_depth_m"])
        self.sigma = max(.5, stereo["disparity_std_px"] * size[0]/calibration["width"])
        self.gray = np.empty(size[::-1], np.uint8)
        self.cost_ms = 0.
        self.reset()

    def reset(self):
        self.previous = None
        self.status = "initializing"

    def _landmarks(self, image, disparity):
        valid = cv2.inRange(disparity, self.dmin, self.dmax)
        # Reject silhouettes and depth holes, particularly moving piece edges.
        mask = cv2.erode(valid, None)
        features = cv2.goodFeaturesToTrack(image, 224, .012, 9, mask=mask, blockSize=5)
        if features is None or len(features) < self._minimum:
            return None
        pts = features.reshape(-1, 2)
        u, v = np.rint(pts).astype(np.int32).T
        d = disparity[v, u]
        smooth = np.ones(len(u), bool)
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            smooth &= np.abs(disparity[v+dy, u+dx] - d) <= 2.5*self.sigma
        z = self.fb / d
        xyz = np.column_stack(((pts-self.center)/self.f * z[:, None], z))
        height = xyz @ self.rotation[2] + self.origin[2]
        # Prefer stationary floor and distant background over close raised clutter.
        good = smooth & ((np.abs(height) < .12) | (z > 1.5))
        if np.count_nonzero(good) < self._minimum:
            return None
        return pts[good], xyz[good]

    def _reject(self, reason):
        self.status = reason
        return None

    def observe(self, gray, disparity, captured_s, *, blocked=False):
        start = time.perf_counter()
        try:
            now = int(captured_s * 1_000_000)
            if blocked or gray.shape != self.gray.shape or disparity.shape != gray.shape:
                self.reset()
                return self._reject("blocked" if blocked else "resolution")
            prev = self.previous
            # Limit work to ~30 Hz on 60+ Hz feeds. Keep exact endpoint IDs
            # when skipping frames, so an increment can never be applied twice.
            if prev and 0 < now-prev[0] < 30_000:
                return self._reject("skipped")
            current = self._landmarks(gray, disparity)
            if current is None:
                self.reset()
                return self._reject("insufficient_texture_or_depth")
            try:
                if not prev:
                    return self._reject("initializing")
                dt = (now-prev[0])*1.e-6
                if not .005 <= dt <= .12:
                    return self._reject("time_gap")
                return self._solve(gray, disparity, prev, dt)
            finally:
                self.previous = (now, *current)
                np.copyto(self.gray, gray)
        except (cv2.error, FloatingPointError, ValueError, OverflowError):
            self.reset()
            return self._reject("solver_error")
        finally:
            self.cost_ms = (time.perf_counter()-start)*1000.

    def _solve(self, image, disparity, previous, dt):
        stamp, px, points = previous
        h, w = image.shape
        q, ok, error = cv2.calcOpticalFlowPyrLK(self.gray, image, px, None, **self._flow)
        keep = ((ok.ravel() > 0) & (error.ravel() < 25) & (q[:, 0] >= 2) & (q[:, 0] < w-2)
                & (q[:, 1] >= 2) & (q[:, 1] < h-2))
        if keep.sum() < self._minimum:
            return self._reject("lost_tracks")
        q, px, points = q[keep], px[keep], points[keep]
        reverse, valid, _ = cv2.calcOpticalFlowPyrLK(image, self.gray, q, None, **self._flow)
        u, v = np.rint(q).astype(np.int32).T
        d = disparity[v, u]
        keep = ((valid.ravel() > 0) & (np.sum((px-reverse)**2, axis=1) < .65**2)
                & (d >= self.dmin) & (d <= self.dmax))
        q, points, d = q[keep], points[keep], d[keep]
        if len(q) < self._minimum:
            return self._reject("inconsistent_tracks")
        success, r, t, indices = cv2.solvePnPRansac(
            points, q, self.k, None, iterationsCount=55, reprojectionError=1.65,
            confidence=.995, flags=cv2.SOLVEPNP_AP3P)
        if not success or indices is None or len(indices) < self._minimum:
            return self._reject("no_consensus")
        support = indices.ravel()
        r, t = cv2.solvePnPRefineLM(points[support], q[support], self.k, None, r, t)
        rotation = cv2.Rodrigues(r)[0]
        projected = points @ rotation.T + t.ravel()
        z = np.maximum(projected[:, 2], 1.e-6)
        e = (projected[:, :2]/z[:, None] * self.f + self.center) - q
        e2 = np.sum(e*e, axis=1)
        keep = (e2 <= 1.65**2) & (np.abs(self.fb/z-d) < 3*self.sigma)
        count = int(keep.sum())
        if count < self._minimum or count < .65*len(q):
            return self._reject("weak_consensus")
        spread = np.ptp(q[keep], axis=0)
        if spread[0] < w*.34 or spread[1] < h*.18:
            return self._reject("localized_motion")
        # PnP maps previous landmarks INTO the current optical frame. Invert
        # before conjugating with the measured mount, including its lever arm.
        inverse = self.rotation @ rotation.T
        body = inverse @ self.rotation.T
        delta = self.origin - body @ self.origin - inverse @ t.ravel()
        yaw = math.atan2(body[1, 0], body[0, 0])
        rms = float(math.sqrt(e2[keep].mean()))
        if not (np.isfinite(delta).all() and body[2, 2] >= math.cos(math.radians(3.))
                and abs(delta[2]) <= .045 and abs(yaw) <= dt*9. + .01
                and math.hypot(*delta[:2]) <= dt*5.5 + .01 and rms <= 1.15):
            return self._reject("implausible_motion")
        self.status = "tracking"
        return dict(from_us=stamp, delta=(float(delta[0]), float(delta[1]), yaw),
                    inliers=count, inlier_fraction=count/len(q), rms_px=rms)
