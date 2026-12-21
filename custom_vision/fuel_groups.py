"""FUEL image groups. No range is inferred from a union of boxes."""

from math import isfinite


def validate_joint_settings(settings, pickup=None):
    """A reversed pair has identical tensor dimensions but unsafe pickup semantics."""
    if settings.get("backend") not in ("opencv_onnx", "tensorrt"):
        return
    names = settings.get("labels")
    if not isinstance(names, list) or len(names) != 2:
        return
    if {str(name).strip().lower() for name in names} == {"fuel", "robot"}:
        if names != ["fuel", "robot"]:
            raise ValueError("Joint labels must be exactly [fuel, robot] in training order")
        if pickup is not None and pickup.get("label") != "fuel":
            raise ValueError("Joint pickup.label must be fuel")


def supports_refinement(settings):
    return (settings.get("backend") in ("tensorrt", "opencv_onnx") and settings.get("group_fuel")
            and settings.get("labels") in (["fuel"], ["fuel", "robot"]) and settings.get("task", "detect") == "detect"
            and settings.get("output_format", "yolov8_raw") == "yolov8_raw"
            and settings.get("allowed_class_ids") is None)


def early_grouping(pipeline):
    """Only pixel-only detect pipelines can skip the per-ball records."""
    return (pipeline.get("settings", {}).get("group_fuel", False)
            and pipeline.get("settings", {}).get("task", "detect") == "detect"
            and pipeline.get("pickup", {}).get("mode") != "metric"
            and "stereo" not in pipeline.get("camera", {})
            and (pipeline.get("geometry") or {}).get("target_height_m") is None)


def group_fuel(detections, width, height):
    """Connected neighborhoods of similar-sized, touching or nearly touching FUEL.

    The x sweep discards distant pairs before testing their Euclidean separation.
    Keep the same test as native/fuel_decode.cpp. This fallback also supports
    non-neural pipelines and preview-only grouping of measured 3D targets.
    """
    if len(detections) < 2:
        return detections
    parent = list(range(len(detections)))
    spans = []
    for i, d in enumerate(detections):
        if d.get("label") != "fuel" or d.get("ball_count", 1) != 1:
            continue
        x0, y0, x1, y1 = d["bbox_xyxy"]
        if not (x1 > x0 and y1 > y0 and all(map(isfinite, (x0, y0, x1, y1)))):
            continue
        x, y = (x0+x1)/2, (y0+y1)/2
        r = .65 * max(x1-x0, y1-y0)
        spans.append((x-r, x+r, x, y, r, i))

    def root(i):
        while i != parent[i]:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    spans.sort()
    for k, (_, right, x, y, r, i) in enumerate(spans):
        for m in range(k+1, len(spans)):
            left, _, u, v, s, j = spans[m]
            if left > right:
                break
            if max(r, s) > 1.8*min(r, s) or (x-u)**2 + (y-v)**2 > (r+s)**2:
                continue
            a, b = root(i), root(j)
            if a != b:
                parent[max(a, b)] = min(a, b)

    groups = {}
    for i, d in enumerate(detections):
        groups.setdefault(root(i), []).append(d)
    out = []
    for members in groups.values():
        if len(members) == 1:
            out.append(members[0])
            continue
        boxes = [d["bbox_xyxy"] for d in members]
        x0 = min(b[0] for b in boxes)
        y0 = min(b[1] for b in boxes)
        x1 = max(b[2] for b in boxes)
        y1 = max(b[3] for b in boxes)
        out.append(dict(label="fuel", class_id=members[0].get("class_id", -1),
                        ball_count=len(members), bbox_xyxy=[x0, y0, x1, y1],
                        center=[(x0+x1)/2, (y0+y1)/2],
                        area_fraction=(x1-x0)*(y1-y0)/(width*height),
                        confidence=max(d["confidence"] for d in members),
                        confidence_kind="max_member_score"))
    return out



def plausible_fuel(frame, box):
    """Portable version of the optional yellow circle check in native/fuel_decode.cpp."""
    import numpy as np
    x0, y0, x1, y1 = box
    grid = np.arange(1, 10)
    x = (x0+grid*(x1-x0)/10).astype(int)
    y = (y0+grid*(y1-y0)/10).astype(int)
    b, g, r = frame[y[:, None], x].astype(np.int16).transpose(2, 0, 1)
    gold = (r-b >= 20) & (g-b >= 14) & (r*5 >= g*4) & (g*2 >= r)
    # Allow white specular highlights only with corroborating yellow.
    filled = gold | ((r > 235) & (g > 226) & (b > 180))
    n = int(filled.sum())
    if n < 60 or gold.sum() < 6 or filled[2:7, 2:7].sum() < 22:
        return False
    j, i = np.nonzero(filled)
    i, j = i-4, j-4
    a = n*(i@i)-i.sum()**2
    b = n*(j@j)-j.sum()**2
    c = n*(i@j)-i.sum()*j.sum()
    return bool(289*((a-b)**2+4*c*c) <= 64*(a+b)**2)
