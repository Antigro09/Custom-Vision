"""Time real cameras locally using the same production pipeline with NT and UI disabled."""
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
import resource
import sys
import time

import numpy as np

from .app import Runtime, camera_settings_identity
from .config import load_config


def slowest_window(published, seconds):
    """Minimum deliveries per second over complete (t, t+seconds] intervals."""
    if len(published) < 2 or published[-1] - published[0] < seconds:
        return None
    # The count can decrease only as a delivery leaves the window.
    times = np.asarray(published)
    n = np.searchsorted(times, times[-1] - seconds, side="right")
    ends = np.searchsorted(times, times[:n] + seconds, side="right")
    return float(np.min(ends - np.arange(1, n + 1))) / seconds


class Samples:
    """Sink used only by this CLI. No retained video frames and no network traffic."""

    def __init__(self, warmup, expected_tags=None):
        self.expected_tags = None if expected_tags is None else set(expected_tags)
        self.tag_ids = Counter()
        self.tag_checks = Counter()
        self.tag_metrics = Counter()
        self.tag_frames = 0
        self.reprojection = []
        self.warmup = warmup
        self.motion = Counter()
        self.errors = Counter()
        self.guards = Counter()
        self.columns = defaultdict(list)
        self.first_drops = self.last_drops = self.count = self.with_detections = 0
        self.first = self.last = None
        self.published = []
        self.observations = set()

    def publish(self, packet):
        if packet.get("error"):
            if packet["error"] != "Runtime stopped":
                self.errors[packet["error"]] += 1
            return
        if packet["frame_id"] < self.warmup:
            return
        now = time.monotonic()
        self.published.append(now)
        self.observations.add((packet["frame_id"], packet["capture_monotonic_us"]))
        if self.first is None:
            self.first = now
            self.first_drops = packet.get("dropped_frames", 0)
        self.last = now
        self.last_drops = packet.get("dropped_frames", 0)
        self.count += 1
        if packet.get("vo_status"):
            self.motion[packet["vo_status"]] += 1
        self.with_detections += int(bool(packet.get("detections")))
        if packet.get("type") == "apriltag":
            self.tag_frames += 1
            detections = packet.get("detections", [])
            ids = [d["id"] for d in detections]
            present = set(ids)
            self.tag_ids.update(present)
            self.tag_checks["duplicate_ids"] += len(ids) - len(present)
            self.tag_checks["valid_3d_poses"] += sum(bool(d.get("pose_valid")) for d in detections)
            if self.expected_tags is not None:
                self.tag_checks["expected_observations"] += len(self.expected_tags)
                self.tag_checks["correct_ids"] += len(present & self.expected_tags)
                self.tag_checks["missing_ids"] += len(self.expected_tags - present)
                self.tag_checks["unexpected_ids"] += len(present - self.expected_tags)
                self.tag_checks["exact_frames"] += int(present == self.expected_tags and len(ids) == len(present))
            for d in detections:
                if d.get("pose_valid") and d.get("reprojection_error_px") is not None:
                    self.reprojection.append(d["reprojection_error_px"])
            for name, value in packet.get("native_timings", {}).items():
                if name.endswith("_ms"):
                    self.columns["tag_" + name].append(value)
                elif name in ("adaptive_matches", "recovery_attempts", "recovered_tags"):
                    self.tag_metrics[name] += value
        depth = packet.get("_pickup", {}).get("depth")
        if depth is not None:
            self.guards[("unknown", "clear", "blocked")[depth[0]]] += 1
        for name in ("queue_ms","latency_ms","processing_ms","detector_ms","localization_ms","depth_ms","vo_ms"):
            if name in packet:
                self.columns[name].append(packet[name])
        for name, value in packet.get("inference_timings", {}).items():
            if name.endswith("_ms"):
                self.columns["object_"+name].append(value)

    def close(self):
        pass

    def report(self):
        def stats(values):
            return dict(zip(("p50","p95","p99","max"), np.percentile(values,[50,95,99,100]).round(3).tolist()))
        scale = 1024*1024 if sys.platform == "darwin" else 1024
        tags = {}
        if self.tag_frames:
            tags["tags"] = dict(frames=self.tag_frames, frames_per_id=dict(self.tag_ids),
                                expected_ids=sorted(self.expected_tags) if self.expected_tags is not None else None,
                                recovery=dict(self.tag_metrics),
                                reprojection_error_px=stats(self.reprojection) if self.reprojection else None,
                                **self.tag_checks)
        return dict(**tags, sampled=self.count, stereo_motion=dict(self.motion), with_detections=self.with_detections, depth_guard=dict(self.guards),
                    delivered_fps=round((self.count-1)/(self.last-self.first),2)
                    if self.count > 1 and self.last > self.first else None,
                    slowest_1s_fps=slowest_window(self.published, 1),
                    slowest_10s_fps=slowest_window(self.published, 10),
                    dropped_between_samples=self.last_drops-self.first_drops, errors_including_warmup=dict(self.errors),
                    peak_process_mib=round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/scale,1),
                    timing={key: stats(values) for key, values in self.columns.items()})


class CameraSamples:
    def __init__(self, profiles, warmup, frames, expected_tags=None):
        self.samples = {p["name"]: Samples(warmup, expected_tags) for p in profiles}
        self.frames = frames

    def publish(self, packet):
        sink = self.samples[packet["pipeline"]]
        # A faster device may finish before another camera exits warmup.
        if sink.count < self.frames:
            sink.publish(packet)

    def close(self):
        pass


def run(config, frames, warmup, expected_tags=None):
    cfg = load_config(config)
    active = [p for p in cfg["pipelines"] if p.get("enabled", True)]
    role = cfg.get("device_role")
    shared = (role is None and len(active) == 2
              and {p["type"] for p in active} == {"apriltag", "object"}
              and camera_settings_identity(active[0]["camera"]) == camera_settings_identity(active[1]["camera"]))
    if expected_tags is not None and (any(type(i) is not int or i < 0 for i in expected_tags)
                                      or not any(p["type"] == "apriltag" for p in active)):
        raise ValueError("Expected IDs require a tag pipeline and nonnegative integers")
    single_tag = role is None and len(active) == 1 and active[0]["type"] == "apriltag"
    supported = (shared or single_tag or (role == "orange_pi_5_tags" and 1 <= len(active) <= 4)
                 or (role == "jetson_objects" and len(active) == 1))
    if (not supported
            or not 2 <= frames <= 20000 or not 0 <= warmup <= 1000):
        raise ValueError("Use 1-4 tag cameras, one Jetson pair or one shared tag/object reader and a bounded benchmark")
    cfg["networktables"]["enabled"] = cfg["dashboard"]["enabled"] = False
    runtime = Runtime(cfg, max_frames=frames+warmup)
    runtime.publisher.close()
    sink = runtime.publisher = CameraSamples(active, warmup, frames, expected_tags)
    status = runtime.run()
    rows = [dict(pipeline=p["name"], backend=p["settings"].get("backend", "pupil" if p["type"] == "apriltag" else "contour"),
                 **sink.samples[p["name"]].report()) for p in active]
    report = dict(device_role=role, requested=frames, warmup=warmup,
                  age_limit_ms=cfg["max_frame_age_ms"],
                  clock="Host read completion to pre-publication, ignoring USB/exposure and radio latency",
                  **(rows[0] if len(rows) == 1 else {"cameras": rows}))
    if shared:
        left, right = sink.samples.values()
        report["paired_observations"] = len(left.observations & right.observations)
        if report["paired_observations"] != frames:
            status = 1
    return status or int(any(r["sampled"] != frames for r in rows)), report


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--config", type=Path, required=True)
    cli.add_argument("--frames", type=int, default=600)
    cli.add_argument("--warmup", type=int, default=30)
    cli.add_argument("--report", type=Path)
    cli.add_argument("--expected-tags", type=int, nargs="*", help="IDs visible on every measured frame, or empty for a blank test")
    args = cli.parse_args()
    code, report = run(args.config, args.frames, args.warmup, args.expected_tags)
    text = json.dumps(report, indent=2, allow_nan=False)
    print(text)
    if args.report:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        with args.report.open("x") as f:
            f.write(text+"\n")
    return code


if __name__ == "__main__":
    raise SystemExit(main())
