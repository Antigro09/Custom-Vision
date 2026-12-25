"""Synthetic 20 Hz approach observations, including a weak competing label."""

import sys
from pathlib import Path

import cv2
import numpy as np
import pytest

sibling = Path(__file__).resolve().parents[2] / "FRC-World-Model"
if (sibling / "frc_world_model/fuel_motion.py").is_file():
    sys.path.insert(0, str(sibling))
pytest.importorskip("frc_world_model.fuel_motion")

from custom_vision.driveway.__main__ import MARKS
from custom_vision.driveway.geometry import Plane
from custom_vision.driveway.mono import BallEvidence, packet


@pytest.fixture
def plane():
    # 520 horizontal px/m gives a 78 px diameter for 15 cm FUEL.
    data = {
        "format": "fuel-plane-1",
        "device": "synthetic",
        "size": [1280, 720],
        "points": [[640 - 520 * y, 619 - 160 * x, x, y] for x, y in MARKS],
    }
    return Plane(data, "synthetic")


def observe(plane, history, n, issue=None):
    # One pixel of forward image motion per exposure. The second anchor
    # jitters left and vertically, with IoU below 0.80 on the same disk.
    u, v = 734, 359 + n
    dx = (6, 7, 8, 9)[n % 4]
    pad = (4, 3, 3, 2)[n % 4]
    frame = np.zeros((720, 1280, 3), np.uint8)
    cv2.circle(frame, (u, v), 39, (0, 200, 245), -1)
    fuel = dict(label="fuel", class_id=0, confidence=(0.87, 0.82, 0.85, 0.80)[n % 4],
                bbox_xyxy=[u - 39, v - 39, u + 39, v + 39])
    other = dict(label="robot", class_id=1, confidence=0.31,
                 bbox_xyxy=[u - dx - 39, v - 39 - pad, u - dx + 39, v + 39 + pad])
    boxes = [fuel, other]
    if issue == "distinct":
        other["bbox_xyxy"] = [u + 60, v - 39, u + 138, v + 39]
    elif issue == "oversized":
        other["bbox_xyxy"] = [u - 100, v - 100, u + 100, v + 100]
    elif issue == "clipped":
        frame[:, u + 12:] = 0
    elif issue == "missing":
        frame = None
    elif issue == "multiple":
        boxes.append(dict(other))
    elif issue == "strong":
        other["confidence"] = 0.50
    elif issue == "predicted":
        fuel["predicted"] = True
    elif issue == "uncertain":
        plane.rms = 0.12
    return packet(plane, 42, 1 + n * 50_000, boxes, [{"id": 7, "index": 0}],
                  frame, evidence=history)


def test_disk_lock_survives_competing_anchor_jitter_and_reports_current_position(plane):
    history = BallEvidence()
    for n in range(32):
        row = observe(plane, history, n)
        if n < 3:
            assert not row
        else:
            assert row[1:4] == [42, 1 + n * 50_000, 7]
            assert row[4:] == pytest.approx([(260 - n) / 160, -94 / 520], abs=1e-6)


@pytest.mark.parametrize("issue", [
    "distinct", "oversized", "clipped", "missing", "multiple", "strong",
    "predicted", "uncertain",
])
def test_bad_current_frame_stops_even_after_lock_and_requires_new_evidence(plane, issue):
    history = BallEvidence()
    for n in range(8):
        row = observe(plane, history, n)
    assert len(row) == 6
    rms = plane.rms
    for n in range(8, 13):
        assert not observe(plane, history, n, issue)
    plane.rms = rms
    assert [bool(observe(plane, history, n)) for n in range(13, 17)] == [
        False, False, False, True
    ]


@pytest.mark.parametrize("size,age,wait", [(6, 7000, .013), (6, 25000, 0), (0, 5000, 0), (3, 5000, 0), (6, 125000, 0)])
def test_publish_buffer_preserves_stamp_and_never_delays_loss(monkeypatch, size, age, wait):
    from custom_vision.driveway import mono
    from unittest.mock import Mock
    source = mono.Sender.__new__(mono.Sender)
    source.clock = Mock()
    source.clock.capture_server_us.return_value = 45678
    source.pub = Mock()
    source.nt = Mock()
    source.boot = 45
    source.plane = source.evidence = None
    row = [1, 45, 45678, 3, 1.56, -.14][:size]
    monkeypatch.setattr(mono, "packet", lambda *args: row)
    clock = Mock()
    clock.monotonic_ns.return_value = (1000000 + age) * 1000
    monkeypatch.setattr(mono, "time", clock)
    source.send(1000000, [], [], None)
    if wait:
        clock.sleep.assert_called_once_with(wait)
    else:
        clock.sleep.assert_not_called()
    source.pub.set.assert_called_once_with(row if age < 120000 else [])
