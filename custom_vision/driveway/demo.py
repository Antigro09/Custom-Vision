"""Synthetic detector boxes. Only current observations enter the real tracking pipeline."""

from random import Random

from .geometry import SIZE, Plane, Scene


def project(x, y):
    return (640 - 780 * y / (x + 0.22), 110 + 620 / (x + 0.22))


def demo():
    fit = [(0.98, 0.83), (0.98, -0.83), (2, 1.55), (2, -1.55), (4, 2.0), (4, -2.0)]
    checks = [(1.3, 0), (2.2, 0.5), (3.2, -0.8)]
    data = {
        "format": "fuel-plane-1",
        "device": "synthetic",
        "size": SIZE,
        "points": [[*project(x, y), x, y] for x, y in fit + checks],
    }
    scene = Scene(Plane(data, "synthetic"))
    rng = Random(1086)
    frames = []
    for i in range(161):
        t = i / 25
        dt = min(max(0, t - 0.36), 1.8 / 0.65)
        x = 1.9 + 0.06 * dt
        y = -1.35 + 1.8 * dt - 0.325 * dt**2
        # A second pass rolls the far right ball towards the near single.
        s = min(max(t - 3.1, 0), 1.6 / 0.64)
        travel = 1.6 * s - 0.32 * s * s
        balls = [
            (x, y),
            (2.88, 0.83),
            (3.18, 0.52),
            (3.31, 1.06),
            (1.34, -0.76),
            (3.5 - 0.96 * travel, -1.44 + 0.28 * travel),
        ]
        detections = []
        pixels = []
        for j, (x, y) in enumerate(balls):
            u, v = project(x, y)
            r = 58 / (x + 0.22)
            pixels.append([u, v, r])
            if j == 0 and 40 <= i < 46:
                continue
            u += rng.gauss(0, 0.65)
            v += rng.gauss(0, 0.6)
            detections.append(
                {
                    "label": "fuel",
                    "class_id": 0,
                    "bbox_xyxy": [u - r, v - r, u + r, v + r],
                    "confidence": round(rng.uniform(0.89, 0.99), 2),
                }
            )
        frames.append(
            dict(
                t=t,
                pixels=pixels,
                detections=detections,
                link="off",
                **scene.update(t, detections),
            )
        )
    return {
        "title": "Crossing roll",
        "source": "Synthetic replay",
        "mode": "Stationary",
        "demo": True,
        "frames": frames,
        "start": 28,
    }
