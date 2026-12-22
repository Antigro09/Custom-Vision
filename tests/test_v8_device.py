"""Check the device-side metrics and Python 3.10-compatible model hashing."""

import hashlib

import pytest

from scripts.jetson_v8_report import agreement, summarize
from scripts.stage_v8 import sha


def test_streamed_model_hash(tmp_path):
    path = tmp_path / "test.onnx"
    for data in (b"", b"abc", b"xy" * 600_000):
        path.write_bytes(data)
        assert sha(path) == hashlib.sha256(data).hexdigest()


def test_live_cadence_uses_capture_clock_and_counts_gaps():
    packet = {
        "connected": True,
        "dropped_frames": 1,
        "detector_ms": 5.0,
        "processing_ms": 6.0,
        "queue_ms": 1.0,
        "latency_ms": 7.0,
        "frame_size": [1280, 720],
        "inference_timings": {"cuda_preprocess": True},
        "detections": [{"label": "robot"}],
    }
    rows = [dict(packet, capture_monotonic_us=t) for t in (0, 33_333, 100_000)]
    result = summarize([*rows, {"connected": False}])
    assert result["frames"] == 3 and result["other_packets"] == 1
    assert result["reader_skips"] == 1
    assert result["cuda_preprocessed"] == 3
    assert result["objects_reported"] == {"fuel": 0, "robot": 3}
    assert result["fps"] == 20 and result["capture_gap_over_50ms"] == 1
    with pytest.raises(ValueError):
        summarize([rows[0], rows[0]])
    with pytest.raises(ValueError):
        summarize([])


def test_device_agreement_is_one_to_one_and_class_specific():
    ref = dict(label="robot", confidence=0.9, bbox_xyxy=[1, 2, 11, 22])
    hit = dict(ref, confidence=0.8)
    rows = [{"v8": [ref], "jetson": [hit, hit, dict(hit, label="fuel")]}]
    stats = agreement(rows, "v8", "robot")
    assert stats["matched"] == stats["device_only"] == 1
    assert stats["desktop_only"] == 0
    assert stats["abs_confidence_delta_p50_95"] == pytest.approx([0.1, 0.1])
    assert agreement(rows, "v8", "fuel")["abs_confidence_delta_p50_95"] is None


def test_grouped_pipeline_counts_cluster_and_rejects_changed_frame():
    from scripts.jetson_v8_report import check_grouping

    ref = dict(label="fuel", confidence=0.9, bbox_xyxy=[1, 2, 11, 12])
    frames = [{
        "size": [100, 200],
        "sha256": "first",
        "jetson": [ref, dict(ref, bbox_xyxy=[11, 2, 21, 12])],
    }]
    raw = dict(panel="replay", reference="r", model="m", temporal=False, engine="e")
    cluster = dict(ref, bbox_xyxy=[1, 2, 21, 12], ball_count=2)
    row = dict(sha256="first", ms=3, hits=[cluster])
    grouped = dict(raw, grouped=True, rows=[row])
    stats = check_grouping(frames, raw, grouped)
    assert stats["clusters"] == stats["frames_agreeing"] == 1
    row["sha256"] = "different"
    with pytest.raises(ValueError):
        check_grouping(frames, raw, grouped)


def test_builder_level_override_keeps_fp16_and_rejects_invalid(tmp_path, monkeypatch):
    import os
    import subprocess
    from pathlib import Path

    if Path("/usr/src/tensorrt/bin/trtexec").is_file():
        pytest.skip("Only exercise the PATH stub, never run the hardware builder")
    stub = tmp_path / "trtexec"
    stub.write_text('#!/bin/sh\necho "$@"\n')
    stub.chmod(0o755)
    monkeypatch.setenv("PATH", str(tmp_path) + os.pathsep + os.environ["PATH"])
    monkeypatch.delenv("VISION_TRT_BUILDER_LEVEL", raising=False)
    command = ["bash", "scripts/build_engine.sh", "input.onnx", "out.engine"]
    default = subprocess.check_output(command, text=True)
    assert "--builderOptimizationLevel=4" in default
    monkeypatch.setenv("VISION_TRT_BUILDER_LEVEL", "2")
    assert subprocess.check_output(command, text=True) == default.replace(
        "--builderOptimizationLevel=4", "--builderOptimizationLevel=2"
    )
    assert "--fp16" in default
    monkeypatch.setenv("VISION_TRT_BUILDER_LEVEL", "6")
    assert subprocess.run(command).returncode == 2


def test_dashboard_cadence_uses_receipt_times_and_skip_deltas():
    from scripts.jetson_v8_report import dashboard_window

    fields = dict(pipeline="intake_objects", gpu_step_ms="7", latency_ms="11",
                  detector_ms="10", detections="0")
    a = dict(fields, age_ms="133", frame_id="3", reader_skips_total="2")
    b = dict(fields, age_ms="33", frame_id="4", reader_skips_total="3")
    stats = dashboard_window([a, b])
    assert stats["receipt_fps"] == 10
    assert stats["reader_skips"] == stats["receipt_gaps_over_50ms"] == 1
    with pytest.raises(ValueError):
        dashboard_window([b, a])
