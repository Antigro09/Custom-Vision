"""Replay V8 on matched pixels with real DepthAI messages and synthetic Z.

No live camera, NT connection, dashboard or robot commands. No accuracy claims.
Private replay input files belong in build/, never in a release.
"""
import argparse
from collections import Counter
from datetime import timedelta
import hashlib
import json
from pathlib import Path
import time

import cv2
import numpy as np

from custom_vision import app, oak
from custom_vision.config import load_config
from custom_vision.java_stream import encode


def prepare(data, output):
    """Use the previous independently labeled still frames, never invent labels."""
    source = data / "joint-v8-replay"
    records = json.loads((source / "frames.json").read_text())
    output.mkdir(parents=True, exist_ok=False)
    counts = Counter()
    for r in records:
        if (r["group"] == "fuel-regression-v5" and r["size"] == [1280, 720]
                and r.get("truth")):
            group = "fuel"
        elif (r["group"] == "mounted-south-v4" and r["size"] == [640, 360]
              and any(h["label"] == "robot" for h in r.get("truth", []))):
            group = "mounted"
        else:
            continue
        if counts[group] >= 16:
            continue
        path = (source / r["file"]).resolve()
        if not path.is_relative_to(data.resolve()):
            raise ValueError("Replay path outside data directory")
        buf = path.read_bytes()
        if hashlib.sha256(buf).hexdigest() != r["sha256"]:
            raise ValueError("Replay image hash changed")
        im = cv2.imdecode(np.frombuffer(buf, np.uint8), cv2.IMREAD_COLOR)
        if list(im.shape[1::-1]) != r["size"]:
            raise ValueError("Wrong input resolution")
        im = cv2.resize(im, oak.MODE)
        planar = cv2.cvtColor(im, cv2.COLOR_BGR2YUV_I420).ravel()
        pixels = im.shape[0]*im.shape[1]
        u, v = np.split(planar[pixels:], 2)
        nv12 = np.concatenate([planar[:pixels], np.column_stack([u,v]).ravel()])
        nv12.tofile(output / f"{group}-{counts[group]:03d}.nv12")
        counts[group] += 1
    if counts != {"fuel":16, "mounted":16}:
        raise ValueError(f"Incomplete replay {counts}")
    print("Prepared private replay", dict(counts))


def message(dai, nv12, z_mm, seq):
    """Only the message type, conversion and detector run on real software here."""
    group = dai.MessageGroup()
    transform = dai.ImgTransformation(*oak.MODE)
    transform.setIntrinsicMatrix([[800.,0.,640.], [0.,800.,360.], [0.,0.,1.]])
    for name, fmt, data in (("rgb",dai.ImgFrame.Type.NV12,nv12),
                            ("depth",dai.ImgFrame.Type.RAW16,z_mm)):
        frame = dai.ImgFrame()
        frame.setWidth(oak.MODE[0])
        frame.setHeight(oak.MODE[1])
        frame.setType(fmt)
        frame.setData(data.view(np.uint8).ravel())
        frame.setTransformation(transform)
        frame.setSequenceNum(seq)
        group[name] = frame
    stamp = dai.Clock.now() - timedelta(milliseconds=10)
    group["rgb"].setTimestamp(stamp)
    group["depth"].setTimestamp(stamp - timedelta(milliseconds=2))
    return group


def summary(values):
    return [round(float(v), 3) for v in np.percentile(values,[50,95])]


def replay(folder, config, repeats):
    import depthai as dai

    cfg = load_config(config)
    cfg["networktables"]["enabled"] = cfg["dashboard"]["enabled"] = False
    p = cfg["pipelines"][0]
    if p["camera"]["backend"] != "depthai" or "pickup" in p or p["settings"]["backend"] != "tensorrt":
        raise ValueError("Replay requires the camera-only OAK V8 profile")
    files = sorted(folder.glob("*.nv12"))
    if not files:
        raise ValueError("No replay frames")
    frames = [np.fromfile(f, dtype=np.uint8) for f in files]
    if not all(f.size == 1280*720*3//2 for f in frames):
        raise ValueError("Wrong replay size")
    runtime = app.Runtime(cfg)
    pipeline = next(iter(runtime.groups.values()))[0]
    det = pipeline[1]
    results = []
    runtime.publisher.publish = results.append
    measured = Counter()
    costs, unpack_ms, detector, post = [], [], [], []
    previous = None
    tested = 0
    z_mm = np.full(oak.MODE[::-1], 1500, np.uint16)
    try:
        for i in range(10 + len(frames)*repeats):
            # Independent stills. Compare raw detector output on the same
            # decoded pixels without carrying tracks across unrelated shots.
            group = message(dai, frames[i % len(frames)], z_mm, i)
            start = time.monotonic()
            bgr, pair, previous = oak.unpack(dai, group, p["camera"]["oak"], previous)
            decoded = time.monotonic()
            det.robot_tracks.reset()
            runtime._process_pipeline(pipeline, bgr, i, pair.captured_s, 0, {}, pair=pair)
            finished = time.monotonic()
            payload = results.pop()
            if not payload["connected"]:
                raise RuntimeError(payload["error"])
            if payload["objects"]["valid"] or "_pickup" in payload or payload["_java"][0] != 0:
                raise ValueError("Uncommissioned metric output")
            if not payload["inference_timings"].get("cuda_preprocess"):
                raise ValueError("Missing CUDA preprocessing")
            if payload["oak"]["skew_ms"] != 2.:
                raise ValueError("Wrong synchronization")
            # Exercise the binary path locally, with network output disabled.
            encode(dict(payload, packet_seq=i), 0, 1)
            det.robot_tracks.reset()
            reference = det.process(bgr, captured=pair.captured_s)
            def boxes(detections):
                return [(d["label"], tuple(d["bbox_xyxy"]), d.get("ball_count",1), d["confidence"])
                        for d in detections]
            if boxes(reference) != boxes(payload["detections"]):
                raise ValueError(f"Changed detector result on frame {i}")
            if i < 10:
                continue
            for hit in payload["detections"]:
                measured[hit["label"]+"_boxes"] += 1
                if hit.get("oak_depth"):
                    xyz = hit["oak_depth"]["surface_xyz_m"]
                    if xyz[2] != 1.5 or hit.get("ball_count",1) > 1:
                        raise ValueError("Bad depth conversion or invented group center")
                    measured[hit["label"]+"_with_Z"] += 1
            costs.append(1000*(finished-start))
            unpack_ms.append(1000*(decoded-start))
            detector.append(payload["detector_ms"])
            post.append(payload["localization_ms"])
            tested += 1
        if not measured["fuel_with_Z"] or not measured["robot_with_Z"]:
            raise ValueError("Need single FUEL and robot boxes to test Z")
        print(json.dumps(dict(synthetic_depth=True, depthai=dai.__version__, distinct_frames=len(frames),
            measured_frames=tested, matching_frames=tested, counts=measured, p50_p95_ms=dict(
                unpack=summary(unpack_ms), detector=summary(detector), geometry=summary(post),
                received_message_to_result=summary(costs))), indent=2))
    finally:
        det.close()
        runtime.publisher.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--prepare", type=Path, metavar="PRIVATE_DATA")
    parser.add_argument("--config", type=Path, default=Path("config/v8-oak-d-s2.yaml"))
    parser.add_argument("--repeats", type=int, default=5)
    args = parser.parse_args()
    if args.prepare:
        prepare(args.prepare, args.folder)
    else:
        replay(args.folder, args.config, args.repeats)


if __name__ == "__main__":
    main()
