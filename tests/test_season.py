"""Exercise production configuration, detector/enrichment, raw encoder and publisher."""
from copy import deepcopy
import json
from pathlib import Path
import time
from types import SimpleNamespace

import cv2
import ntcore
import numpy as np
import pytest
import yaml

from custom_vision import app, profile_camera
from custom_vision.config import load_config, validate_config
from custom_vision.java_stream import HEADER, METRIC, OBJECT, MOTION, camera_info, encode
from custom_vision.practice import binding, signature
from custom_vision.publisher import Publisher
from custom_vision.revisions import geometry_revisions
from custom_vision.season import java
from scripts.demo_apriltags import fixture

ROOT = Path(__file__).resolve().parents[1]


def profile():
    cfg = load_config(ROOT/"config/orange-pi-four.yaml")
    image, calibration, layout = fixture()
    cfg["field_layout_data"] = layout
    cfg["max_frame_age_ms"] = 1000
    for i, p in enumerate(cfg["pipelines"]):
        p["camera"].update(source=i, width=1280, height=800, capture_correction_uncertainty_ms=.5,
                           capture_correction_verified=True)
        p.update(calibration_data=calibration,
                 robot_to_camera=dict(translation_m=[.21, .0, .60], rotation_rpy_deg=[0.,0.,0.]))
        p["settings"].update(backend="pupil", quad_decimate=2., max_ambiguity=.3)
    return cfg, image


def test_setup_only_generates_trusted_rig_for_measured_inputs():
    clean = load_config(ROOT/"config/orange-pi-four.yaml")
    assert "new VisionRig(" not in java(clean)
    assert all(p["settings"]["threads"] == 1 for p in clean["pipelines"])
    cfg, _ = profile()
    p = cfg["pipelines"][0]
    revisions = geometry_revisions(p, cfg)
    code = java(cfg)
    assert f'CustomCamera.tags("front_tags", {binding(p, revisions)}L)' in code
    assert f'new VisionRig({signature(revisions["field_layout_revision"])}L, frontTags, leftTags, rearTags, rightTags)' in code
    assert f'rigCamera1=front_tags,{binding(p, revisions)}' in code
    p["camera"]["capture_correction_verified"] = False
    assert 'CustomCamera.tags("front_tags");' in java(cfg)
    p["camera"]["capture_correction_verified"] = True
    cfg["pipelines"][1]["camera"]["source"] = "/dev/video0"
    assert 'CustomCamera.tags("left_tags");' in java(cfg)
    p["camera"]["width"] = 640
    assert 'CustomCamera.tags("front_tags");' in java(cfg)
    assert "CustomCamera.objects" in java(load_config(ROOT/"config/jetson-track.yaml"))


def test_drop_in_sources_use_distinct_fields_and_close_each_subscription_once():
    jetson = load_config(ROOT/"config/jetson-track.yaml")
    pi, _ = profile()
    board = java(pi, class_file=True)
    intake = java(jetson, class_file=True)
    assert board.startswith("package frc.robot;") and "class TagCameras " in board
    assert "class ObjectCameras " in intake and "public final CustomCamera intakeObjects =" in intake
    assert "intakeObjects.close();" in intake and "intakeObjects" not in board
    assert "public final VisionRig rig =" in board and board.count(".close();") == 1
    assert "rig.close();" in board and "frontTags.close();" not in board
    pi["pipelines"][0]["camera"]["capture_correction_verified"] = False
    partial = java(pi, class_file=True)
    assert "frontTags.close();" in partial and partial.count(".close();") == 2
    template = java(load_config(ROOT/"config/orange-pi-four.yaml"), class_file=True)
    assert template.count(".close();") == 4 and "new VisionRig(" not in template
    assert "private final CustomCamera frontTags =" in java(pi)
    assert "private final CustomCamera intakeObjects =" in java(jetson)


def test_unknown_timing_and_malformed_config():
    clean = yaml.safe_load((ROOT/"config/jetson-track.yaml").read_text())
    bad = deepcopy(clean)
    bad["networktables"]["java_stream"] = "true"
    with pytest.raises(ValueError,match="java_stream"):
        validate_config(bad, ROOT)
    clean["pipelines"][0]["pickup"]["visual_odometry"] = True
    with pytest.raises(ValueError,match="metric stereo"):
        validate_config(clean, ROOT)


def test_camera_workers_emit_distinct_physical_sources_and_calibrations(monkeypatch):
    cfg, image = profile()
    gray = cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)
    monkeypatch.setattr(app, "open_camera", lambda _: SimpleNamespace(read=lambda:(True, gray), release=lambda: True))
    runtime = app.Runtime(cfg, max_frames=1)
    packets = []
    runtime.publisher.publish = packets.append
    assert runtime.run() == 0
    good = [p for p in packets if p["connected"]]
    assert len(good) == 4 and len({p["_java"][1] for p in good}) == 4
    for p in good:
        assert p["_practice_tag"] == p["_java"][0] != 0
        assert p["_camera_info"][1:4] == [signature(p["boot_id"]), p["_java"][1], p["_java"][0]]
        p.update(packet_seq=1, time_sync_valid=True, capture_server_us=123456)
        raw = encode(p,*p["_java"])
        header = HEADER.unpack_from(raw)
        assert header[0] == b"CV01" and header[1] == 15 and header[-4] == 3
        assert p["localization"]["inlier_tag_count"] == 3


def test_fast_publication_does_not_throttle_or_mutate_legacy_identity():
    cfg, _ = profile()
    tag = cfg["pipelines"][0]
    meta = camera_info(tag,geometry_revisions(tag,cfg),"boot",15,30)
    assert len(meta) == 26 and meta[5:9] == [900.,900.,640.,400.]
    # NT local mode still exercises the native topic types and options.
    nt = ntcore.NetworkTableInstance.create()
    nt.startLocal()
    pub = Publisher(dict(enabled=False, table="/Bench", java_stream=True, result_period_ms=1000),
                    clock_adapter=SimpleNamespace(capture_server_us=lambda *_: 123456))
    sub = nt.getRawTopic("/Bench/front_tags/camera_v1").subscribe("raw",b"")
    detail = nt.getStringTopic("/Bench/front_tags/result").subscribe("")
    legacy = nt.getDoubleArrayTopic("/Bench/front_tags/practice_pose_v1").subscribe([])
    info = nt.getDoubleArrayTopic("/Bench/front_tags/camera_info_v1").subscribe([])
    pub.instance = nt
    try:
        def emit(i, connected=True, detections=None):
            payload = dict(pipeline="front_tags", type="apriltag", boot_id="boot", frame_id=i,
                frame_size=[1280,800], capture_monotonic_us=10000+i, latency_ms=2., connected=connected,
                detections=detections or [], _practice_tag=30, _java=(30,15), _camera_info=meta)
            pub.publish(payload)
            assert "_java" not in payload and "_camera_info" not in payload
        emit(1)
        emit(2)
        assert HEADER.unpack_from(sub.get())[6] == 1 and legacy.get()[2] == 1
        assert json.loads(detail.get())["packet_seq"] == 0 and list(info.get()) == meta
        emit(3, detections=[{"id": 3}])
        assert sub.get() == b"" and json.loads(detail.get())["detections"] == [{"id": 3}]
        emit(4, False)
        assert HEADER.unpack_from(sub.get())[1] == 2
        assert json.loads(detail.get())["packet_seq"] == 3
    finally:
        for subscriber in (sub,detail,legacy,info):
            subscriber.close()
        nt.stopLocal()
        pub.close()


def test_object_stream_keeps_pixels_and_verified_metric_samples_separate():
    stamp = time.monotonic_ns()//1000
    target = dict(detection_index=0, valid=True, observed=True, predicted=False, track_id=123,
        track_observations=3, method="rectified_stereo_depth", capture_monotonic_us=stamp,
        translation_m=[1.,.1,.075], uncertainty={"max_position_std_m":.03}, optical_depth_m=1.,
        depth_std_m=.07, disparity_px=22., approach={"translation_m":[.9,.09,0.]})
    p = dict(type="object", pipeline="fuel", boot_id="camera", frame_id=5, packet_seq=3,
             connected=True, capture_monotonic_us=stamp, frame_size=[640,480], latency_ms=2.,
             detections=[dict(label="fuel", bbox_xyxy=[5,6,7,8], confidence=.8, yaw_deg=3.,pitch_deg=4.)],
             objects=dict(valid=True,targets=[target],selected_track_id=123))
    motion = dict(from_us=stamp-40000, delta=(.02,.01,.01), inliers=26, inlier_fraction=.84,rms_px=.35)
    raw = encode(p, 77,9,(1,[]),motion)
    assert HEADER.unpack_from(raw)[1] == 17
    assert OBJECT.unpack_from(raw,HEADER.size+5)[6] == -3.
    assert METRIC.unpack_from(raw,len(raw)-MOTION.size-METRIC.size)[0] == 123
    assert MOTION.unpack_from(raw, len(raw)-MOTION.size)[0] == stamp-40000
    target["capture_monotonic_us"] -= 1
    assert len(encode(p,77,9)) == len(raw)-METRIC.size-MOTION.size
    blocked = HEADER.unpack_from(encode(p,77,9,(1,[(1.,1.,.22)]*13),motion))
    assert blocked[2] == 2 and not (blocked[1] & 16)
    for n in (32, 33, 100, 255, 256, 3360, 5376):
        p["detections"] = p["detections"][:1] * n
        wire = encode(p, 77, 9)
        magic, *_, count, discs, points, reserved = HEADER.unpack_from(wire)
        offset = HEADER.size
        if n > 32:
            assert (magic, count) == (b"CV02", 0)
            count = int.from_bytes(wire[offset:offset+4], 'little')
            offset += 4
        else:
            assert magic == b"CV01"
        assert count == n and not (discs or points or reserved)
        assert wire[offset:offset+5] == b"\x04fuel"
        assert len(wire) == offset + 5 + (OBJECT.size+5)*n


def test_profile_four_independent_fps_reports(monkeypatch):
    cfg, image = profile()
    monkeypatch.setattr(profile_camera,"load_config",lambda _: cfg)
    monkeypatch.setattr(app, "open_camera", lambda _: SimpleNamespace(read=lambda:(True, image), release=lambda: True))
    status, report = profile_camera.run(None, 3, 1)
    assert status == 0 and len(report["cameras"]) == 4
    assert all(row["sampled"] == 3 and row["with_detections"] == 3 for row in report["cameras"])


def test_concurrent_tag_publications_share_flush_and_failures_flush_immediately():
    class Capture:
        def publish(self, *_args):
            return self

        def set(self, value):
            self.value = value

    class Instance:
        def __init__(self):
            self.flushes = 0

        def getTable(self, _path):
            return self

        def __getattr__(self, key):
            assert key.startswith("get") and key.endswith("Topic")
            return lambda _: Capture()

        def flush(self):
            self.flushes += 1

    pub = Publisher(dict(enabled=False, java_stream=True, period_ms=5),
                    clock_adapter=SimpleNamespace(capture_server_us=lambda *_: 123456))
    pub.instance = Instance()
    pub.group_tag_cameras(4)

    def send(name="front", kind="apriltag", ok=True):
        pub.publish(dict(type=kind, pipeline=name, connected=ok, frame_id=1, latency_ms=3.,
                         capture_monotonic_us=111, boot_id="abcd", detections=[], frame_size=[640,480]))

    for camera in ("front", "rear", "left", "front"):
        send(camera)
    assert pub.instance.flushes == 0
    assert pub.tables["front"]["camera_v1"].value.startswith(b"CV01")  # already set for periodic NT delivery
    send("right")
    assert pub.instance.flushes == 1
    send("front")
    send("rear",ok=False)
    assert pub.instance.flushes == 2
    send("intake",kind="object")
    assert pub.instance.flushes == 3

def test_camera_batch_tracks_skew_and_recovers_after_dropouts():
    p = Publisher({"enabled": False})
    p.group_tag_cameras(4)
    def batch(times):
        return [p._batch_tag(name, stamp) for name, stamp in zip("flbr", times)]
    # The last worker sends a shared burst. Completion order can differ from capture order.
    assert batch([12_000, 11_000, 11_400, 9_000]) == [True, True, True, False]
    # A phase change immediately ends burst mode, even before a full set arrives.
    assert batch([40_000, 48_333, 56_666, 65_000]) == [True, False, False, False]
    assert batch([73_333, 81_666, 89_999, 98_333]) == [False]*4
    # Observe one complete synchronized group before enabling batching again.
    assert batch([109_000]*4) == [False]*4
    assert batch([142_000]*4) == [True, True, True, False]
    assert batch([175_000]*3) == [True]*3
    assert batch([208_000]*3) == [False]*3
    assert batch([241_000]*4) == [False]*4
    assert batch([274_000]*4) == [True, True, True, False]
