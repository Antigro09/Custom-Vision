"""Exercise opt-in metric association and current-pair join without camera hardware."""

import time
from copy import deepcopy
from types import SimpleNamespace

import numpy as np
import pytest
from test_pickup import CFG, eyes, geometry

from custom_vision import app
from custom_vision.pickup import BLOCKED, DepthWatch
from custom_vision.publisher import wire_packet
from custom_vision.robot_depth import attach_faces
from custom_vision.robot_tracks import RobotTracks


def sample():
    watch = DepthWatch(CFG)
    d = np.zeros((240, 320), np.float32)
    d[40:105, 90:230] = 22
    status, discs = watch.regions(d)
    assert status == BLOCKED and len(discs) == 1
    hit = {
        "label": "robot",
        "class_id": 1,
        "confidence": 0.8,
        "bbox_xyxy": [84, 30, 232, 105],
    }
    return (
        RobotTracks().update([hit], [], 1.0, (320, 240)),
        watch.candidates,
        (status, discs),
    )


@pytest.mark.parametrize(
    "change",
    [
        "ambiguous",
        "duplicates",
        "weak",
        "missing",
        "invalid",
        "wrong",
        "distant",
        "marginal",
    ],
)
def test_no_ambiguous_or_unmeasured_update(change):
    hits, faces, _ = sample()
    if change == "ambiguous":
        faces *= 2
    if change == "duplicates":
        hits.append(dict(hits[0], robot_track_id=8))
    if change == "weak":
        hits[0]["temporal_recovery"] = True
    if change == "missing":
        faces = []
    if change == "invalid":
        faces[0]["face_xy_m"][0] = float("nan")
    if change == "wrong":
        faces[0]["frame"] = "camera"
    if change == "distant":
        faces[0]["bbox_xyxy"] = [10, 10, 20, 20]
    if change == "marginal":
        hits[0]["confidence"] = 0.238
    attach_faces(hits, faces)
    assert all("robot_observation" not in h for h in hits)


def test_headless_current_pair(monkeypatch):
    data = eyes()
    hits, faces, depth = sample()
    g = geometry()
    g.joint_fuel = True
    detector = SimpleNamespace(
        geometry=g,
        robot_tracks=object(),
        process=lambda image, captured: hits,
        depth_watch=SimpleNamespace(
            overlap=True, observe=lambda pair: depth, candidates=faces
        ),
    )
    monkeypatch.setattr(app, "make_detector", lambda *_: detector)
    cap = SimpleNamespace(
        read=lambda: (True, np.concatenate((data.left, data.right), axis=1)),
        release=lambda: True,
    )
    monkeypatch.setattr(app, "open_camera", lambda *_: cap)
    runtime = app.Runtime(
        {
            "pipelines": [deepcopy(CFG)],
            "max_frame_age_ms": 500,
            "networktables": {"enabled": False},
            "dashboard": {"enabled": False},
        },
        max_frames=1,
    )
    published = []
    runtime.publisher.publish = published.append
    cap.last_capture_monotonic = time.monotonic()
    runtime.camera_worker(next(iter(runtime.groups.values())))
    packet = published[0]
    assert packet["_pickup"]["depth"] == depth
    robot = wire_packet(packet)["detections"][0]
    assert robot["robot_observation"]["face_xy_m"] == pytest.approx(
        depth[1][0][:2], abs=1e-6
    )
    assert robot["robot_observation"]["radius_m"] == pytest.approx(
        depth[1][0][2], abs=1e-6
    )
    assert robot["robot_relative"]["valid"] is False
    assert packet["objects"]["targets"] == []
