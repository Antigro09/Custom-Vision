"""Stationary, offline only. Carry image IDs into the calibrated world-model estimator."""

from frc_world_model.fuel_motion import HORIZONS, MAX_MISS, Hit, Track, rank

from .assist import TrackAssist, dimensions


class AssistedScene:
    def __init__(self, plane, drag=0.65):
        self.plane = plane
        self.drag = drag
        self.image = TrackAssist()
        self.tracks = {}
        self.epoch = None

    def update(self, t, strong, weak, epoch=0):
        if self.epoch != epoch:
            self.image.reset()
            self.tracks.clear()
            self.epoch = epoch
        dets = self.image.update(t, strong, weak)
        self.tracks = {
            k: v for k, v in self.tracks.items() if t - v.history[-1][0] <= MAX_MISS
        }
        excluded = {}
        for i, d in enumerate(dets):
            if d.get("label") != "fuel":
                continue
            k = d.get("assist_id")
            if k is None:
                excluded[str(i)] = (
                    "Overlap" if d.get("ambiguous") else "Need clear single"
                )
                continue
            uv = dimensions(d)[:2]
            hit = self.plane.observation(i, uv)
            if hit is None:
                excluded[str(i)] = (
                    "Uncertain range" if self.plane.contains(uv) else "Outside survey"
                )
                continue
            if d.get("assisted"):
                if k not in self.tracks:
                    excluded[str(i)] = "No map track"
                    continue
                hit = Hit(hit.x, hit.y, min(0.25, 1.4 * hit.sigma), i)
            self.tracks.setdefault(k, Track(k)).add(t, hit, self.drag)
        tracks = [
            v.record(t)
            for v in self.tracks.values()
            if v.history[-1][0] == t or len(v.history) >= 3
        ]
        # Only a current strong hit may nominate a pickup.
        clear = [
            tr
            for tr in tracks
            if tr["index"] is not None and not dets[tr["index"]].get("assisted")
        ]
        return {
            "detections": dets,
            "tracks": tracks,
            "choices": {str(h): rank(clear, (0.0, 0.0), h) for h in HORIZONS},
            "pose": (0.0, 0.0, 0.0),
            "survey": self.plane.outline,
            "excluded": excluded,
            "reason": None,
        }
