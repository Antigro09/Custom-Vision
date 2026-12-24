"""Offline temporal association for a fixed camera. All scores stay unmodified."""

import itertools
import math
from dataclasses import dataclass, field

from ..objects import decode_yolo_output
from ..robot_tracks import STRONG, WEAK, overlap

MIN_SCORE = 0.04
MAX_GAP = 0.30


def proposals(raw, transform):
    """Read unused FUEL evidence from the same V8 inference. No second network."""
    if raw.shape != (1, 6, 5376):
        raise ValueError("Expected the raw 512px V8 grid")
    fuel, robot = raw[0, 4:6]
    take = (fuel >= MIN_SCORE) & (fuel < STRONG) & (robot < WEAK) & (fuel > robot)
    if not take.any():
        return []
    return decode_yolo_output(
        raw[:, :, take], ["fuel", "robot"], transform, MIN_SCORE, 0.45
    )


def usable(d, weak=False):
    if (
        d.get("label") != "fuel"
        or d.get("class_id") != 0
        or d.get("ball_count", 1) != 1
        or d.get("predicted")
        or d.get("temporal_recovery")
        or d.get("assisted")
    ):
        return False
    score = d["confidence"]
    x, y, r, b = d["bbox_xyxy"]
    return (
        0 < x < r < 1280
        and 0 < y < b < 720
        and (MIN_SCORE <= score < STRONG if weak else STRONG <= score <= 1)
    )


def dimensions(d):
    l, t, r, b = d["bbox_xyxy"]
    return (l + r) * 0.5, (t + b) * 0.5, r - l, b - t


@dataclass
class _Path:
    key: int
    samples: list = field(default_factory=list)
    last_strong: float = 0.0
    confirmations: int = 0

    def observe(self, t, box, weak):
        if not weak:
            self.last_strong = t
            self.confirmations += 1
        self.samples = [s for s in self.samples if t - s[0] <= 0.23]
        self.samples.append((t, *box))

    def support_window(self, scale):
        # Renew only with a coherent run of recent observations. A projected
        # position on its own cannot renew a track or add a new observation.
        if self.confirmations < 2:
            return 0.20
        if self.confirmations >= 3 and len(self.samples) >= 3:
            points = [s[1:3] for s in self.samples]
            length = sum(math.dist(a, b) for a, b in itertools.pairwise(points))
            if self.samples[-1][0] - self.samples[0][0] >= 0.09 and math.dist(
                points[0], points[-1]
            ) >= max(0.50 * scale, 0.85 * length):
                return 0.90
        return 0.42

    def forecast(self, t):
        last, x, y, w, h = self.samples[-1]
        lag = t - last
        # Use only recent, actual camera centers. A missing frame never updates velocity.
        if len(self.samples) == 1:
            return x, y, w, h, lag, 0.0
        span = last - self.samples[0][0]
        if span < 0.02:
            return x, y, w, h, lag, 0.0
        avg = sum(s[0] - last for s in self.samples) / len(self.samples)
        times = [s[0] - last - avg for s in self.samples]
        denom = sum(v * v for v in times)

        def fit(axis):
            values = [s[axis] for s in self.samples]
            slope = sum(a * b for a, b in zip(times, values, strict=True)) / denom
            return values[-1] + slope * lag, slope

        u, vx = fit(1)
        v, vy = fit(2)
        return u, v, w, h, lag, math.hypot(vx, vy)


class TrackAssist:
    """One-to-one image associations before projection. Each weak hit needs recent V8 support."""

    def __init__(self):
        self.serial = 0
        self.reset()

    def reset(self):
        self.time = None
        self.paths = {}

    def update(self, t, strong, weak):
        if not math.isfinite(t) or (self.time is not None and t <= self.time):
            raise ValueError("Use increasing capture timestamps")
        self.time = t
        self.paths = {
            k: p
            for k, p in self.paths.items()
            if t - p.samples[-1][0] <= (MAX_GAP if len(p.samples) >= 3 else 0.13)
        }
        out = [dict(d) for d in strong]
        main = {i: dimensions(d) for i, d in enumerate(out) if usable(d)}
        candidates = []
        for d in weak:
            if not self.paths or not usable(d, True):
                continue
            # Weak proposals are suppressed separately. Never add a second box on a clear hit.
            if any(overlap(d["bbox_xyxy"], out[i]["bbox_xyxy"]) > 0.32 for i in main):
                continue
            candidates.append(d)
        boxes = {
            **main,
            **{len(out) + j: dimensions(d) for j, d in enumerate(candidates)},
        }
        # Local search keeps many separated balls cheap. Resolve ambiguous merges by
        # retaining the prior motion of both IDs rather than fitting the shared center.
        cells = {}
        for i, (u, v, _, _) in boxes.items():
            cells.setdefault((int(u // 64), int(v // 64)), []).append(i)
        costs = {}
        for k, path in self.paths.items():
            x, y, w, h, lag, speed = path.forecast(t)
            scale = math.sqrt(w * h)
            established = len(path.samples) >= 2
            radius = max(8.0, scale * (0.63 + 2 * lag if established else 1.15))
            can_help = (
                established
                and speed > scale * 1.1
                and lag <= 0.16
                and t - path.last_strong <= path.support_window(scale)
            )
            bootstrap = not established and lag <= 0.08 and t - path.last_strong <= 0.08
            for a in range(
                math.floor((x - radius) / 64), math.floor((x + radius) / 64) + 1
            ):
                for b in range(
                    math.floor((y - radius) / 64), math.floor((y + radius) / 64) + 1
                ):
                    for i in cells.get((a, b), ()):
                        faint = i not in main
                        if (
                            faint
                            and not can_help
                            and not (
                                bootstrap
                                and candidates[i - len(out)]["confidence"] >= 0.12
                            )
                        ):
                            continue
                        u, v, r, s = boxes[i]
                        dist = math.hypot(u - x, v - y)
                        ratio = max(w / r, r / w, h / s, s / h)
                        if dist > radius or ratio > 1.85:
                            continue
                        if faint and (
                            ratio > 1.52
                            or dist
                            > max(6, scale * (0.60 if bootstrap else 0.39 + 1.1 * lag))
                        ):
                            continue
                        cost = (
                            dist / scale + 0.22 * (ratio - 1) + (0.12 if faint else 0.0)
                        )
                        costs.setdefault(i, []).append((cost, k))

        edges = []
        for i, choices in costs.items():
            choices.sort()
            if len(choices) > 1 and choices[1][0] - choices[0][0] < 0.15:
                if i in main:
                    out[i]["ambiguous"] = True
                continue
            edges.append((i not in main, *choices[0], i))
        taken = set()
        n = len(out)
        for _, _, k, i in sorted(edges):
            if k in taken:
                if i in main:
                    out[i]["ambiguous"] = True
                continue
            if i in main:
                d = out[i]
            else:
                d = {**candidates[i - n], "assisted": True}
                if any(
                    overlap(d["bbox_xyxy"], other["bbox_xyxy"]) > 0.32
                    for other in out[n:]
                ):
                    continue
                # A single strong sample can seed velocity with a plausible next box.
                # Require three prior centers before publishing any recovery.
                if len(self.paths[k].samples) >= 3:
                    out.append(d)
            d["assist_id"] = k
            self.paths[k].observe(t, boxes[i], i not in main)
            taken.add(k)
        for i, box in main.items():
            if "assist_id" in out[i] or out[i].get("ambiguous"):
                continue
            self.serial += 1
            path = _Path(self.serial)
            path.observe(t, box, False)
            self.paths[path.key] = path
            out[i]["assist_id"] = path.key
        # Even a repeated fine-tuned box remains advisory on the survey map.
        for d in out:
            if d.get("motion_confirmed"):
                d["assisted"] = True
        return out


class MotionConfirmation:
    """Gate additional refit boxes before associating them in a fresh V8 scene.

    Only current, unambiguous above-threshold observations may extend a streak.
    Never replace a V8 recovery, overlap a robot or give a gap credit.
    """

    def __init__(self):
        self.last = None
        self.streaks = {}

    def update(self, t, hits):
        if not math.isfinite(t) or (self.last is not None and t <= self.last):
            raise ValueError("Use increasing capture timestamps")
        recent = self.last is not None and t - self.last <= 0.12
        self.last = t
        streaks = {}
        strong = list(hits["v8"])
        occupied = list(hits["temporal"])
        for d in hits["combined"]:
            key = d.get("assist_id")
            if key is None or d.get("ambiguous") or not usable(d):
                continue
            prior = self.streaks.get(key, 0) if recent else 0
            streaks[key] = prior + 1
            if prior < 2 or any(
                overlap(d["bbox_xyxy"], other["bbox_xyxy"]) > 0.32 for other in occupied
            ):
                continue
            proposal = {**d, "motion_confirmed": True}
            # Image IDs belong to the comparison that produced them.
            del proposal["assist_id"]
            strong.append(proposal)
            occupied.append(proposal)
        self.streaks = streaks
        return strong
