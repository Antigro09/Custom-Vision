"""Bounded second look for a previously decoded tag. No predicted outputs."""
from __future__ import annotations

from math import ceil, hypot


class TagRecovery:
    """A recent center and span can select pixels, never supply an observation.

    The main detector always scans the entire frame. At most one missed ID gets
    a full-resolution crop on this frame. Require an unambiguous new decode of
    that ID at the normal thresholds with zero corrected bits.
    """
    MAX_GAP_S = .12
    MAX_SIDE = 384

    def __init__(self):
        self.recent = {}
        self.shape = None
        self.sequence = 0

    def reset(self):
        self.recent.clear()
        self.shape = None

    def update(self, gray, results, decode, start, *, allow=True):
        if gray.shape != self.shape:
            self.reset()
            self.shape = gray.shape
        self.sequence += 1
        seq = self.sequence
        h, w = self.shape
        seen = {d['id'] for d in results}
        missing = None
        for key, (last, stamp, x, y, span) in tuple(self.recent.items()):
            if not 0 <= start - stamp <= self.MAX_GAP_S or seq - last > 2:
                del self.recent[key]
            elif allow and key not in seen and (missing is None or last < missing[0]):
                missing = (last, key, x, y, span)
        attempted = recovered = 0
        if missing is not None:
            _, key, x, y, span = missing
            radius = max(48, min(self.MAX_SIDE // 2, ceil(1.1 * span + 10)))
            x0, y0 = max(0, round(x)-radius), max(0, round(y)-radius)
            x1, y1 = min(w, round(x)+radius), min(h, round(y)+radius)
            if min(x1-x0, y1-y0) >= 48:
                attempted = 1
                candidates = [d for d in decode(gray[y0:y1, x0:x1])
                              if d['id'] == key and d['hamming'] == 0]
                if len(candidates) == 1:
                    found = candidates[0]
                    cx, cy = found['center']
                    cx, cy = cx + x0, cy + y0
                    extent = self._span(found)
                    if (.5*span <= extent <= 2*span and
                            hypot(cx-x, cy-y) <= max(30., span) and
                            all(2 <= px < x1-x0-2 and 2 <= py < y1-y0-2 for px, py in found['corners'])):
                        found['center'] = [cx, cy]
                        found['corners'] = [[px+x0, py+y0] for px, py in found['corners']]
                        results.append(found)
                        results.sort(key=lambda d: d['id'])
                        recovered = 1

        for d in results:
            key = d['id']
            span = self._span(d)
            if d['hamming'] == 0 and 8 <= span <= 300:
                self.recent[key] = (seq, start, *d['center'], span)
            else:
                self.recent.pop(key, None)
        return attempted, recovered

    @staticmethod
    def _span(d):
        xs, ys = zip(*d['corners'])
        return max(max(xs)-min(xs), max(ys)-min(ys))
