"""Compare the installed Jetson candidate with the laptop reference on identical frames."""
import json
import math
from pathlib import Path
import sys


def boxes(row):
    w, h = row["image_wh"]
    values = row["boxes_xyxy"]
    if (not 0 < w <= 16384 or not 0 < h <= 16384
            or len(values) != sum(row["tp_fp_fn"][:2]) or len(row["scores"]) != len(values)):
        raise ValueError("Invalid prediction counts or dimensions")
    for a, b, c, d in values:
        if not (0 <= a < c <= w and 0 <= b < d <= h):
            raise ValueError("Invalid prediction geometry")
    return values


def overlap(a, b):
    area = lambda r: (r[2]-r[0])*(r[3]-r[1])
    intersection = max(0,min(a[2],b[2])-max(a[0],b[0]))*max(0,min(a[3],b[3])-max(a[1],b[1]))
    return intersection/(area(a)+area(b)-intersection)


def assignment(ious):
    """Maximum total IoU via shortest augmenting paths (square Hungarian algorithm)."""
    size = len(ious)
    # Index 0 is a sentinel for the current free row. Potentials are for
    # minimum cost, so use negative IoU. Storage beyond the input is linear.
    left = [0.0] * (size+1)
    right = [0.0] * (size+1)
    owner = [0] * (size+1)
    previous = [0] * (size+1)
    for row in range(1, size+1):
        owner[0] = row
        col = 0
        costs = [math.inf] * (size+1)
        used = [False] * (size+1)
        while owner[col]:
            used[col] = True
            i = owner[col]
            delta, step = math.inf, 0
            for j in range(1, size+1):
                if used[j]:
                    continue
                change = -ious[i-1][j-1] - left[i] - right[j]
                if change < costs[j]:
                    costs[j], previous[j] = change, col
                if costs[j] < delta:
                    delta, step = costs[j], j
            if not math.isfinite(delta):
                raise ValueError("Invalid matching cost")
            for j in range(size+1):
                if used[j]:
                    left[owner[j]] += delta
                    right[j] -= delta
                else:
                    costs[j] -= delta
            col = step
        while col:
            before = previous[col]
            owner[col] = owner[before]
            col = before
    order = [0] * size
    for j in range(1, size+1):
        order[owner[j]-1] = j-1
    return order


def matched(ref, candidate):
    """One-to-one assignment without a count ceiling or exponential search."""
    a, b = boxes(ref), boxes(candidate)
    if ref["image_wh"] != candidate["image_wh"] or len(a) != len(b):
        raise ValueError("Unequal frame or box counts")
    ious = [[overlap(x, y) for y in b] for x in a]
    for i, j in enumerate(assignment(ious)):
        x, y = a[i], b[j]
        center = math.hypot(x[0]+x[2]-y[0]-y[2],x[1]+x[3]-y[1]-y[3])/2
        yield ious[i][j], center


def compare(ref, target):
    for key in ("model_sha256", "threshold", "iou"):
        if ref[key] != target[key]:
            raise ValueError("Profile mismatch "+key)
    if not target.get("engine_sha256") or target["runtime"] != "TensorRT on device":
        raise ValueError("Need a local TensorRT engine measurement")

    def rows(report):
        return [(r["id"],r["tp_fp_fn"]) for r in report["validation_cases"]]

    if (rows(ref) != rows(target) or ref["synthetic_negatives"] != target["synthetic_negatives"]
            or ref["validation"] != target["validation"]):
        raise ValueError("FP16 changed validation results. Review before camera testing")
    pairs = [pair for a, b in zip(ref["validation_cases"],target["validation_cases"])
             for pair in matched(a,b)]
    if not pairs:
        raise ValueError("No matched predictions for parity")
    low = min(iou for iou, _ in pairs)
    high = max(shift for _, shift in pairs)
    print(f"{len(pairs)} boxes, minimum IoU {low:.4f}, largest center shift {high:.3f} pixels")
    # This threshold only screens for a materially different numerical export.
    # Pixel agreement with the reference cannot certify depth or target position.
    if low < .80:
        raise ValueError("Large box shift at equal counts. Inspect the candidate and local reference")
    print("Same per-image validation counts and synthetic alarm counts. Verify with independent stereo sessions.")
    return low, high


if __name__=="__main__":
    compare(*(json.loads(Path(p).read_text()) for p in sys.argv[1:]))
