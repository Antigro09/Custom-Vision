"""Optional second look at compact clusters of tiny FUEL proposals.

Only for grouped image targets. Weak proposals locate crops, never accepted
detections. All crops share one extra network input and the usual score/NMS.
"""
from dataclasses import dataclass
from math import ceil

import cv2
import numpy as np

try:
    from ._fuel_decode import may_have_cluster
except ImportError:
    may_have_cluster = None

PROPOSAL_FLOOR = .04
COLOR_PROPOSAL_FLOOR = .002
SMALL_SIDE = 16


@dataclass(frozen=True)
class Region:
    left: int
    top: int
    right: int
    bottom: int


@dataclass(frozen=True)
class Tile:
    crop: Region
    view: Region


def regions(raw, t, frame=None):
    """Find spatial support in the already available single-class YOLO output."""
    floor = COLOR_PROPOSAL_FLOOR if frame is not None else PROPOSAL_FLOOR
    if (may_have_cluster is not None and raw.dtype == np.float32 and raw.flags.c_contiguous
            and raw.flags.aligned and not may_have_cluster(raw, floor, SMALL_SIDE)):
        return []
    x, y, width, height, confidence = raw[0]
    # Skip empty and ordinary scenes without any image filtering or new inference.
    use = ((confidence >= floor) & (width > 2) & (height > 2) &
           (width <= SMALL_SIDE) & (height <= SMALL_SIDE) &
           (x >= t.pad_left) & (x < t.pad_left + t.original_width*t.scale_x) &
           (y >= t.pad_top) & (y < t.pad_top + t.original_height*t.scale_y))
    if np.count_nonzero(use) < 4:
        return []
    strong = use & (confidence >= PROPOSAL_FLOOR)
    weak = np.count_nonzero(strong) < 4
    if weak:
        # Sample only proposed centers. Very weak evidence warrants a closer
        # look only if several different positions also have FUEL chroma.
        # This test can never create an accepted detection.
        idx = np.flatnonzero(use)
        px = np.minimum(((x[idx]-t.pad_left)/t.scale_x).astype(int), t.original_width-1)
        py = np.minimum(((y[idx]-t.pad_top)/t.scale_y).astype(int), t.original_height-1)
        blue, green, red = frame[py, px].astype(np.int16).T
        use[idx] = ((red-blue > 35) & (green-blue > 25) &
                    (green*2 >= red) & (red*5 >= green*4))
        if np.count_nonzero(use) < 4:
            return []
    else:
        use = strong
    x, y = x[use], y[use]
    # Occupied cells keep duplicate anchor votes at one location from
    # triggering a crop. Work scales with input size, independently of count.
    gx, gy = x.astype(np.int32)//8, y.astype(np.int32)//8
    grid = np.zeros((ceil(t.input_height/8), ceil(t.input_width/8)), np.uint8)
    grid[gy, gx] = 1
    n, labels = cv2.connectedComponents(cv2.dilate(grid, None))
    ids = labels[gy, gx]
    diameters = np.maximum(width[use], height[use])
    result = []
    for i in range(1, n):
        mask = ids == i
        if np.count_nonzero(mask) < 4:
            continue
        u, v = x[mask], y[mask]
        d = float(np.median(diameters[mask]))
        if min(np.ptp(u), np.ptp(v)) < d or max(np.ptp(u), np.ptp(v)) < 2*d:
            continue
        pad = 2.5*d
        def span(points, offset, scale, length, input_size):
            a = max(0, int((points.min()-pad-offset)/scale))
            b = min(length, ceil((points.max()+pad-offset)/scale))
            # Avoid magnifying blur and compression artifacts on the weakest
            # candidates. Keep at least a native-resolution crop, with a gutter.
            minimum = min(input_size-8, length)
            if weak and b-a < minimum:
                a = max(0, min((a+b-minimum)//2, length-minimum))
                b = a+minimum
            return a, b
        left, right = span(u, t.pad_left, t.scale_x, t.original_width, t.input_width)
        top, bottom = span(v, t.pad_top, t.scale_y, t.original_height, t.input_height)
        result.append(Region(left, top, right, bottom))
    return result


def pack(frame, crops, t):
    """Fit every candidate into one input, or retain the full-frame result."""
    if not crops:
        return None, []
    w, h = t.input_width, t.input_height
    n = len(crops)
    width = max(r.right-r.left for r in crops)
    height = max(r.bottom-r.top for r in crops)
    def fit(cols):
        return min((w//cols-8)/width, (h//ceil(n/cols)-8)/height)
    cols = max(range(1, n+1), key=fit)
    if fit(cols) < 1.5*max(t.scale_x, t.scale_y):
        return None, []
    cw, ch = w//cols, h//ceil(n/cols)
    view = np.full((h, w, 3), 114, np.uint8)
    tiles = []
    for i, r in enumerate(crops):
        a, b = r.right-r.left, r.bottom-r.top
        factor = min((cw-8)/a, (ch-8)/b)
        p, q = round(a*factor), round(b*factor)
        x, y = (i%cols)*cw + (cw-p)//2, (i//cols)*ch + (ch-q)//2
        cv2.resize(frame[r.top:r.bottom, r.left:r.right], (p, q), dst=view[y:y+q, x:x+p])
        tiles.append(Tile(r, Region(x, y, x+p, y+q)))
    return view, tiles

def merge(base, tiles, zoomed, t):
    """Replace only groups that gain members with stronger spatial evidence.

    Discard weak or seam-crossing zoom groups. A straddling primary observation
    vetoes the replacement, so a larger near target cannot be swallowed by it.
    """
    result = list(base)
    for hit in zoomed:
        if hit.get("label") != "fuel" or hit.get("ball_count", 1) < 3 or hit["confidence"] < .75:
            continue
        a, b, c, d = hit["bbox_xyxy"]
        for tile in tiles:
            r, v = tile.crop, tile.view
            if not (v.left < a < c < v.right and v.top < b < d < v.bottom):
                continue
            sx, sy = (r.right-r.left)/(v.right-v.left), (r.bottom-r.top)/(v.bottom-v.top)
            left = r.left+(a-v.left)*sx
            top = r.top+(b-v.top)*sy
            right = r.left+(c-v.left)*sx
            bottom = r.top+(d-v.top)*sy
            # Permit sub-ball jitter, but refuse partial overlaps or a count tie.
            margin = 4/min(t.scale_x, t.scale_y)
            keep, replaced = [], 0
            for old in result:
                x0, y0, x1, y1 = old["bbox_xyxy"]
                if old.get("label") != "fuel" or x0 >= right or y0 >= bottom or x1 <= left or y1 <= top:
                    keep.append(old)
                elif (x0 >= left-margin and x1 <= right+margin and
                      y0 >= top-margin and y1 <= bottom+margin):
                    replaced += old.get("ball_count", 1)
                else:
                    break
            else:
                if replaced < hit["ball_count"]:
                    group = dict(hit, bbox_xyxy=[left, top, right, bottom],
                                 center=[(left+right)*.5, (top+bottom)*.5],
                                 area_fraction=(right-left)*(bottom-top)/(t.original_width*t.original_height))
                    result = keep + [group]
            break
    result.sort(key=lambda hit: -hit["confidence"])
    return result
