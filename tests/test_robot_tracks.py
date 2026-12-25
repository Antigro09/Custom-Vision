"""Real capture time, per-camera lifecycle and robot-only recovery."""

import numpy as np
import pytest

from custom_vision.objects import ObjectPipeline, _detection, letterbox
from custom_vision.robot_tracks import RobotTracks, prepare, validate_tracking

SIZE = (512, 512)
CFG = {
    "temporal_robots": True,
    "backend": "opencv_onnx",
    "labels": ["fuel", "robot"],
    "input_size": list(SIZE),
    "confidence_threshold": 0.25,
    "iou_threshold": 0.45,
}


def robot(x=80, p=0.5):
    return _detection(1, "robot", p, (x, 80, x + 100, 180), *SIZE)


def test_confirmed_motion_needs_current_evidence():
    tracker = RobotTracks()
    first = tracker.update([robot()], [], 1.0, SIZE)[0]
    assert not tracker.update([], [robot(90, 0.21)], 1.015, SIZE)
    second = tracker.update([robot(100)], [], 1.03, SIZE)[0]
    assert first["robot_track_id"] == second["robot_track_id"]
    assert not tracker.update([], [], 1.045, SIZE)
    # A stationary match here would have IoU < .52
    observed = tracker.update([], [robot(140, 0.22)], 1.09, SIZE)[0]
    assert observed["robot_track_id"] == first["robot_track_id"]
    assert observed["temporal_recovery"]
    assert observed["center"] == [190.0, 130.0]
    assert not tracker.update([], [robot(161, 0.22)], 1.131, SIZE)
    assert (
        tracker.update([robot()], [], 1.15, SIZE)[0]["robot_track_id"]
        != first["robot_track_id"]
    )


@pytest.mark.parametrize(
    "time,size", [(1.02, SIZE), (0.9, SIZE), (1.03, (640, 480)), (1.13, SIZE)]
)
def test_invalid_history(time, size):
    t = RobotTracks()
    t.update([robot()], [], 1.0, SIZE)
    t.update([robot()], [], 1.02, SIZE)
    assert not t.update([], [robot(p=0.21)], time, size)


def test_identity_and_no_reuse():
    t = RobotTracks()
    a, b = t.update([robot(), robot(250)], [], 0.01, SIZE)
    assert a["robot_track_id"] != b["robot_track_id"]
    b2, a2 = t.update([robot(245), robot(81)], [], 0.03, SIZE)
    assert (a["robot_track_id"], b["robot_track_id"]) == (
        a2["robot_track_id"],
        b2["robot_track_id"],
    )
    more = t.update(
        [robot(84)], [robot(81, 0.22), robot(241, 0.2), robot(243, 0.19)], 0.06, SIZE
    )
    assert len(more) == 2 and [d["temporal_recovery"] for d in more] == [False, True]
    t.reset()
    assert not t.update([], [robot(p=0.21)], 0.07, SIZE)
    with pytest.raises(ValueError):
        t.update([robot()], [], float("nan"), SIZE)


def test_cold_start_and_consistency():
    t = RobotTracks()
    assert t.update([], [robot(p=0.24)], 0, SIZE)
    assert not t.update([robot(250, 0.26)], [], 0.02, SIZE)
    assert t.update([robot(250, 0.26)], [], 0.04, SIZE)
    assert not t.update([], [robot(250, 0.22)], 0.06, SIZE)
    assert not RobotTracks().update([], [robot(p=0.22)], 0.06, SIZE)


def test_no_edge_recovery():
    t = RobotTracks()
    t.update([robot(0)], [], 0.01, SIZE)
    t.update([robot(0)], [], 0.04, SIZE)
    assert not t.update([], [robot(0, 0.22)], 0.06, SIZE)


def test_duplicate_bumper_fusion_and_fuel_protection():
    wide = robot()
    small = _detection(1, "robot", 0.43, (90, 150, 170, 180), *SIZE)
    ball = dict(_detection(0, "fuel", 0.42, (90, 150, 170, 180), *SIZE), ball_count=4)
    fuel, base, other = prepare(
        [wide, small, ball, robot(188)], [robot(81, 0.244)], SIZE
    )
    assert fuel is ball and other["center"] == [238.0, 130.0]
    assert base == _detection(1, "robot", 0.5, (85, 115, 175, 180), *SIZE)
    assert wide["center"] == [130.0, 130.0]
    assert "robot_track_id" not in wide


def test_candidate_class_contract():
    raw = np.array(
        [
            [
                [100, 220, 355, 426],
                [90] * 4,
                [20] * 4,
                [20] * 4,
                [0.1, 0.24, 0.01, 0.01],
                [0.24, 0.23, 0.16, 0.26],
            ]
        ],
        np.float32,
    )
    _, transform = letterbox(np.zeros((512, 512, 3), np.uint8), 512)
    candidates = RobotTracks().weak_candidates(raw, transform)
    raw.fill(0)
    assert len(candidates) == 1 and candidates[0]["center"] == [100.0, 90.0]


def test_opt_in_only():
    assert ObjectPipeline({}).robot_tracks is None
    assert validate_tracking(CFG)
    for k, v in {
        "backend": "hsv",
        "labels": ["robot"],
        "input_size": 416,
        "task": "segment",
        "output_format": "yolo26_end2end",
        "confidence_threshold": 0.35,
        "iou_threshold": 0.4,
        "allowed_class_ids": [1],
        "temporal_robots": "true",
    }.items():
        with pytest.raises(ValueError, match="temporal_robots"):
            validate_tracking(dict(CFG, **{k: v}))


def test_app_path_requires_real_clock_and_keeps_fuel(monkeypatch, tmp_path):
    from unittest.mock import MagicMock

    import cv2

    path = tmp_path / "test.onnx"
    path.touch()
    net = MagicMock()
    monkeypatch.setattr(cv2.dnn, "readNetFromONNX", lambda p: net)
    # One ball and one robot. Exactly one pass on every image.
    raw = np.array(
        [[[40, 200], [42, 130], [20, 84], [20, 80], [0.45, 0.01], [0.08, 0.56]]],
        np.float32,
    )
    net.forward.return_value = raw
    frame = np.zeros((512, 512, 3), np.uint8)
    camera = ObjectPipeline(dict(CFG, model_path=str(path)))
    with pytest.raises(ValueError, match="timestamp"):
        camera.process(frame)
    first = camera.process(frame, captured=3.0)
    camera.process(frame, captured=3.03)
    raw[0, 5, 1] = 0.205
    nxt = camera.process(frame, captured=3.06)
    assert first[0] == nxt[0] and first[0]["label"] == "fuel"
    assert nxt == [first[0]]
    recovered, = camera.unconfirmed_robots
    assert recovered["robot_track_id"] == first[1]["robot_track_id"]
    assert recovered["temporal_recovery"]
    raw[0, 5, 1] = 0
    assert camera.process(frame, captured=3.09) == [first[0]]
    assert not camera.unconfirmed_robots
    assert net.forward.call_count == 4
    for tracked in (True, False):
        if not tracked:
            camera.robot_tracks = None
        for i, score in enumerate((0.499, 0.50, 0.51)):
            raw[0, 5, 1] = score
            result = camera.process(frame, captured=4.0 + i * .03)
            assert first[0] in result
            assert len(result) == (2 if score >= 0.50 else 1)
    camera.close()


def test_clip_continuity_counts_gaps_separately():
    from scripts.drive_report import clip_ids

    def sample(i, key, start=False):
        hits = [dict(robot(), robot_track_id=key)] if key else []
        return {
            "role": "new",
            "index": i,
            "truth": [robot()],
            "tracked": hits,
            "start": start,
        }

    rows = [
        sample(0, 1, True),
        sample(1, 1),
        sample(2, 2),
        sample(3, None),
        sample(4, 2),
        sample(25, 3, True),
    ]
    assert clip_ids(rows, "tracked") == {
        "links": 2,
        "switches": 1,
        "found_after_gap": 1,
        "same_id_after_gap": 1,
    }
    rows[-1]["truth"].append(robot(240))
    with pytest.raises(ValueError, match="identity"):
        clip_ids(rows, "tracked")


def test_track_check_does_not_allow_permuted_ids():
    from scripts.drive_runtime import same_tracks

    a = dict(robot(), robot_track_id=1, temporal_recovery=False)
    b = dict(robot(240), robot_track_id=2, temporal_recovery=False)
    assert same_tracks([a, b], [b, a])
    assert not same_tracks(
        [a, b], [dict(a, robot_track_id=2), dict(b, robot_track_id=1)]
    )


def test_video_replay_never_counts_context_as_empty_scene():
    from scripts.drive_viewer import group

    with pytest.raises(ValueError, match="Missing labels"):
        group(None, [{"known": []}])


def test_viewer_matches_the_same_target_once():
    from scripts.drive_viewer import view

    frame = {"truth": [robot(), robot(280)], "tracked": [robot(), robot(82)]}
    page = view(frame, "tracked", "robot")
    assert page["miss"] == [1]
    assert [d[1] for d in page["boxes"]] == ["matched", "extra", "miss"]
