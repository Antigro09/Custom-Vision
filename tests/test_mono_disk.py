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
    source.last_hold = Mock()
    source.in_hold = False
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


def test_shadowed_disk_uses_box_coverage_and_separate_tracks(plane):
    # At ~1.89 m the yellow rim was 62 px wide within a 70 px model
    # box. Its weak second label covered about 78 x 75 px, shifted left.
    frame = np.zeros((720, 1280, 3), np.uint8)
    boxes = []
    tracks = []
    for i, u in enumerate((585, 695)):
        cv2.circle(frame, (u, 360), 34, (0, 200, 245), -1)
        boxes.append(dict(label="fuel", class_id=0, confidence=.76,
                          bbox_xyxy=[u-38, 322, u+38, 398]))
        tracks.append(dict(index=i, id=i+5))
    for u in (585, 695):
        boxes.append(dict(label="robot", class_id=1, confidence=.34,
                          bbox_xyxy=[u-49, 322, u+37, 404]))
    evidence = BallEvidence()
    for i in range(12):
        if i % 2:
            boxes[2], boxes[3] = boxes[3], boxes[2]
        result = packet(plane, 4, 50000*i+1, boxes, tracks, frame, evidence)
        if i < 3:
            assert not result
        else:
            assert result[3::3] == [5, 6]
    for i, bad in enumerate((
        dict(boxes[2], confidence=.50),
        dict(boxes[2], bbox_xyxy=[540, 320, 735, 400]),
        dict(boxes[2], bbox_xyxy=[610, 320, 681, 400]),
        boxes[3],
    )):
        assert not packet(plane, 4, 600001+i*50000, boxes[:2]+[bad, boxes[3]],
                          tracks, frame, evidence)

def test_hold_diagnostics_latch_first_cause_and_never_replace_target_packets():
    from custom_vision.driveway import mono
    from unittest.mock import Mock, call
    sender = mono.Sender.__new__(mono.Sender)
    sender.clock = Mock()
    sender.clock.capture_server_us.side_effect = [100, 200, 300, 400]
    sender.nt = Mock()
    sender.boot = 42
    sender.last_hold = Mock()
    sender.in_hold = False
    sender._publish = Mock(side_effect=[
        "Mono held · yellow rim shape", "Mono held · confirming disk 1/4",
        "Mono observations", "Mono held · object in view"
    ])
    for t in range(4):
        sender.send(t, [], [], None)
    assert sender.last_hold.set.call_args_list == [
        call("42 | 100 | Mono held · yellow rim shape"),
        call("42 | 400 | Mono held · object in view"),
    ]


def test_current_disk_with_touching_carpet_pixels_still_needs_four_frames(plane):
    from custom_vision.driveway.mono import _disk_evidence
    frame = np.zeros((720, 1280, 3), np.uint8)
    faint = cv2.cvtColor(np.uint8([[[23, 110, 190]]]), cv2.COLOR_HSV2BGR)[0, 0].tolist()
    cv2.circle(frame, (671, 391), 8, faint, -1)
    cv2.circle(frame, (640, 360), 39, (0, 196, 255), -1)
    fuel = dict(label="fuel", class_id=0, confidence=.80, bbox_xyxy=[601, 321, 679, 399])
    other = dict(label="robot", class_id=1, confidence=.34, bbox_xyxy=[595, 320, 678, 401])
    assert _disk_evidence(plane, frame, fuel, other)[0] == 4
    history = BallEvidence()
    tracks = [{"index": 0, "id": 7}]
    for i in range(8):
        row = packet(plane, 1, 50_000*i+1, [fuel, other], tracks, frame, history)
        assert bool(row) == (i >= 3)
    # When the area is genuinely yellow, the same protrusion disqualifies
    # the disk. A prior lock must never supply a missing rim.
    cv2.circle(frame, (671, 391), 8, (0, 196, 255), -1)
    assert not packet(plane, 1, 400001, [fuel, other], tracks, frame, history)
    assert history.reason == "yellow rim residual"


def test_offline_gate_audit_checks_both_counterfactuals(tmp_path, plane):
    from custom_vision.driveway.session import Recorder
    from scripts.check_mono_replay import check
    path = tmp_path / "saved"
    frame = np.zeros((720, 1280, 3), np.uint8)
    cv2.circle(frame, (640, 360), 39, (0, 196, 255), -1)
    fuel = dict(label="fuel", class_id=0, confidence=.81, bbox_xyxy=[601, 321, 679, 399])
    other = dict(label="robot", class_id=1, confidence=.34, bbox_xyxy=[601, 321, 679, 399])
    recorder = Recorder(path, "synthetic", plane, stationary=True)
    try:
        for i in range(5):
            ds = [fuel, other if i < 4 else dict(other, confidence=.50)]
            recorder.add(frame, 50000*i+1, ds, dict(link="off", rows=[], epoch=0))
    finally:
        recorder.close()
    counts, held = check(path)
    assert counts == dict(frames=5, conflicts=5, accepted=4, confirmed=1, guard_checks=10)
    assert held == {"object in view": 1}


def test_shadow_must_touch_real_rim_and_cannot_fill_a_missing_segment(plane):
    from custom_vision.driveway.mono import _disk_evidence, _fit_disk
    frame = np.zeros((720, 1280, 3), np.uint8)
    fuel = dict(label="fuel", class_id=0, confidence=.86, bbox_xyxy=[601, 321, 679, 399])
    weak = dict(label="robot", class_id=1, confidence=.34, bbox_xyxy=fuel["bbox_xyxy"])
    dim = cv2.cvtColor(np.uint8([[[10, 95, 105]]]), cv2.COLOR_HSV2BGR)[0, 0].tolist()
    cv2.circle(frame, (640, 360), 39, (0, 196, 255), -1)
    pixels = np.nonzero(frame[388:, :, 2])
    frame[388:][pixels] = dim
    assert _fit_disk(plane, frame, fuel, weak)[1] == "yellow rim shape"
    assert _disk_evidence(plane, frame, fuel, weak) == (4, "")
    assert _disk_evidence(plane, frame, fuel, dict(weak, confidence=.50))[0] == 0
    frame[388:393] = 0
    assert _disk_evidence(plane, frame, fuel, weak)[0] == 0
    frame[382:] = 0
    assert _disk_evidence(plane, frame, fuel, weak)[0] == 0
