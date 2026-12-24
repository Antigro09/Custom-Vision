"""Offline tracking checks. No private camera data required."""

import math
import sys
from collections import Counter
from pathlib import Path

import numpy as np
import pytest

from custom_vision.driveway.assist import TrackAssist, proposals
from custom_vision.objects import letterbox


def ball(x, score=0.8, y=200, w=54):
    return {
        "label": "fuel",
        "class_id": 0,
        "bbox_xyxy": [x - w / 2, y - w / 2, x + w / 2, y + w / 2],
        "center": [x, y],
        "confidence": score,
    }


def test_proposals_require_weak_fuel_without_robot_or_accepted_anchor():
    _, trans = letterbox(np.zeros((720, 1280, 3), np.uint8), 512)
    raw = np.zeros((1, 6, 5376), np.float32)
    raw[0, :, 0] = [100, 210, 24, 24, 0.17, 0.01]
    raw[0, :, 1] = [200, 210, 24, 24, 0.22, 0.18]
    raw[0, :, 2] = [300, 210, 24, 24, 0.25, 0.01]
    raw[0, :, 3] = [400, 210, 24, 24, 0.11, 0.12]
    raw[0, :, 4] = [480, 210, 24, 24, 0.02, 0.01]
    (d,) = proposals(raw, trans)
    assert d["center"][0] == pytest.approx(250)
    assert d["confidence"] == pytest.approx(0.17)
    with pytest.raises(ValueError):
        proposals(raw[:, :, :2], trans)


def test_weak_hits_cannot_seed_restart_or_continue_forever():
    tracker = TrackAssist()
    assert not tracker.update(0, [], [ball(285, 0.2)])
    strong = ball(300)
    tracker.update(0.05, [strong], [])
    assert "assist_id" not in strong
    assert not tracker.update(0.1, [], [ball(315, 0.19)])  # private velocity seed only
    assert not tracker.update(0.15, [], [ball(330, 0.1)])
    (found,) = tracker.update(0.2, [], [ball(345, 0.1)])
    assert found["assisted"] and found["confidence"] == 0.1 and found["assist_id"] == 1
    assert not tracker.update(0.26, [], [ball(363, 0.2)])
    tracker.reset()
    assert not tracker.update(0.02, [], [ball(382, 0.16)])
    with pytest.raises(ValueError):
        tracker.update(0.02, [], [])
    with pytest.raises(ValueError):
        tracker.update(math.nan, [], [])


def test_no_ghosts_size_jump_stationary_or_duplicate():
    for weak in (
        [],
        [ball(450, 0.18)],
        [ball(360, 0.18, w=22)],
        [{**ball(360, 0.15), "predicted": True}],
        [{**ball(360, 0.15), "ball_count": 2}],
    ):
        tracker = TrackAssist()
        for i in range(3):
            tracker.update(i * 0.05, [ball(300 + 20 * i)], [])
        assert not tracker.update(0.15, [], weak)
    tracker = TrackAssist()
    for i in range(8):
        tracker.update(0.05 * i, [ball(300)], [])
    assert not tracker.update(0.40, [], [ball(302, 0.2)])
    for i in range(4):
        assert (
            len(
                tracker.update(
                    0.45 + 0.05 * i, [ball(300 + i * 20)], [ball(302 + i * 20, 0.19)]
                )
            )
            == 1
        )


def test_merge_coasts_and_separation_preserves_direction_with_reversed_input():
    tracker = TrackAssist()
    for i in range(4):
        ds = tracker.update(i * 0.05, [ball(400 + 20 * i), ball(560 - 20 * i)], [])
        assert [d["assist_id"] for d in ds] == [1, 2]
    (merged,) = tracker.update(0.20, [ball(480)], [])
    assert merged["ambiguous"] and "assist_id" not in merged
    assert not tracker.update(0.25, [], [])
    a, b = tracker.update(0.30, [ball(440), ball(520)], [])
    assert [a["assist_id"], b["assist_id"]] == [2, 1]
    assert tracker.update(0.70, [ball(550)], [])[0]["assist_id"] == 3


def test_counterflow_without_a_ball_count_cap():
    tracker = TrackAssist()
    boxes = [
        ball(70 + i * 55, y=120 + j * 75, w=32) for i in range(20) for j in range(7)
    ]
    assert len(tracker.update(0.01, boxes, [])) == 140
    ds = tracker.update(0.06, boxes[::-1], [])
    assert len({d["assist_id"] for d in ds}) == 140


def world():
    sibling = Path(__file__).resolve().parents[2] / "FRC-World-Model"
    if str(sibling) not in sys.path:
        sys.path.insert(0, str(sibling))
    pytest.importorskip("frc_world_model.fuel_motion")


def test_assist_is_current_evidence_but_never_a_pickup_or_persistent_id_across_epochs():
    world()
    from frc_world_model.fuel_motion import Hit

    from custom_vision.driveway.assisted_scene import AssistedScene

    class Survey:
        outline = ()

        def observation(self, i, uv):
            return Hit(2, (640 - uv[0]) * 0.002, 0.015, i)

    scene = AssistedScene(Survey())
    for i in range(4):
        prior = scene.update(i * 0.05, [ball(300 + i * 15)], [])
    assert prior["choices"]["0.5"]
    current = scene.update(0.20, [], [ball(360, 0.15)])
    assert current["tracks"][0]["index"] == 0
    assert current["detections"][0]["assisted"]
    assert not any(current["choices"].values())
    hold = scene.update(0.25, [], [])
    assert hold["tracks"][0]["index"] is None
    assert not hold["detections"] and not any(hold["choices"].values())
    assert not scene.update(0.01, [], [ball(390, 0.1)], epoch=1)["tracks"]


def test_extra_predictions_do_not_get_matching_credit():
    world()
    from scripts.assist_scores import score_boxes, score_close

    stats = {"temporal": Counter()}
    hits = {"temporal": [ball(200), {**ball(201, 0.1), "assisted": True}]}
    score_boxes(stats, [ball(200)["bbox_xyxy"], ball(300)["bbox_xyxy"]], hits)
    score_close(stats, [(200, 200), (300, 200)], hits)
    score_close(stats, None, hits)
    assert stats["temporal"]["tp"] == stats["temporal"]["assisted_fp"] == 1
    assert stats["temporal"]["close_scored"] == 1
    assert stats["temporal"]["close_both"] == 0
    assert stats["temporal"]["close_fp"] == 1


def test_weak_streak_needs_recent_motion_and_a_strong_anchor():
    tracker = TrackAssist()
    for i in range(4):
        tracker.update(0.05 * i, [ball(300 + 18 * i)], [])
    for i in range(4, 21):
        (d,) = tracker.update(i * 0.05, [], [ball(300 + 18 * i, 0.12)])
        assert d["assisted"] and d["assist_id"] == 1
    assert not tracker.update(1.1, [], [ball(696, 0.18)])
    tracker.reset()
    tracker.update(0, [ball(400)], [])
    tracker.update(0.1, [ball(445)], [])
    assert not tracker.update(0.15, [], [ball(468, 0.09)])


def test_no_camera_update_while_hidden_and_no_recovery_after_gap():
    tracker = TrackAssist()
    for i in range(5):
        tracker.update(i * 0.05, [ball(300 + 15 * i)], [])
    assert not tracker.update(0.25, [], [])
    assert not tracker.update(0.30, [], [])
    assert not tracker.update(0.4, [], [ball(420, 0.22)])
    assert tracker.update(0.45, [ball(435)], [])[0]["assist_id"] == 1


def test_speed_proxy_uses_the_same_side_and_includes_the_threshold():
    from scripts.assist_scores import fast_indices

    boxes = {
        str(i): [ball(x)["bbox_xyxy"], ball(600)["bbox_xyxy"]]
        for i, x in [(1, 200), (2, 225), (6, 400), (7, 424)]
    }
    assert fast_indices(boxes, 1, 4) == [0]
    assert fast_indices(boxes, 2, 4) == [0]
    assert fast_indices(boxes, 6, 4) == []
    assert fast_indices(boxes, 7, 4) == []


def test_opening_clip_is_disjoint_and_unknown_labels_never_count_as_empty(
    tmp_path, monkeypatch
):
    from scripts import assist_scores

    labels = tmp_path / "lead.json"
    labels.write_text('{"0":null,"1":[]}')
    data = {"frames": [{"t": 0.0}, {"t": 0.05}]}
    seen = []
    monkeypatch.setattr(assist_scores, "frame", lambda _, i: i)

    def detect(i):
        seen.append(i)
        return {"v8": [ball(220)], "candidate": []}, {"v8": [], "candidate": []}

    with pytest.raises(ValueError, match="overlap"):
        assist_scores.score_lead(labels, detect, data, None, 1)
    assert not seen
    result = assist_scores.score_lead(labels, detect, data, None, 2)
    assert seen == [0, 1]
    assert result["excluded"] == 1
    assert result["scores"]["temporal"]["frames"] == 1
    assert result["scores"]["temporal"]["fp"] == 1
    assert not result["scores"]["candidate"]["fp"]


def test_motion_confirmation_resets_on_gap_ambiguous_or_recovered_and_never_replaces_v8():
    from custom_vision.driveway.assist import MotionConfirmation

    gate = MotionConfirmation()
    d = {**ball(240), "assist_id": 19}

    def check(t, proposal=d, occupied=()):
        return gate.update(
            t, {"v8": [], "temporal": list(occupied), "combined": [proposal]}
        )

    assert check(0) == check(0.05) == []
    assert check(0.10, {**d, "assisted": True}) == []
    assert check(0.15) == check(0.20) == []
    assert check(0.25, {**d, "ambiguous": True}) == []
    assert check(0.30) == check(0.35) == []
    assert check(0.54) == check(0.59) == []
    assert check(0.64, occupied=[ball(241)]) == []
    assert check(0.69, occupied=[{**ball(242), "label": "robot", "class_id": 1}]) == []
    (accepted,) = check(0.74)
    assert accepted["motion_confirmed"]
    assert "assist_id" not in accepted
    assert "motion_confirmed" not in d
    with pytest.raises(ValueError):
        check(0.74)


def test_side_by_side_boxes_record_losses_even_when_totals_tie():
    world()
    from scripts.assist_scores import score_boxes

    truth = [ball(x)["bbox_xyxy"] for x in [200, 300]]
    stats = {k: Counter() for k in ("temporal", "combined", "confirmed")}
    hits = {
        "temporal": [ball(200)],
        "combined": [ball(300)],
        "confirmed": [ball(200), ball(300)],
    }
    assert score_boxes(stats, truth, hits) == {
        "temporal": 1,
        "combined": 1,
        "confirmed": 2,
    }
    assert (stats["combined"]["gained"], stats["combined"]["lost"]) == (1, 1)
    assert (stats["confirmed"]["gained"], stats["confirmed"]["lost"]) == (1, 0)


def test_separate_control_checks_every_window_and_requires_contiguous_timestamps(
    tmp_path,
):
    world()
    import json

    from scripts.assist_scores import score_extra

    file = tmp_path / "extra.json"
    for indices in ([5], [21], [57], [91], [65, 67], [150]):
        file.write_text(json.dumps({str(i): [] for i in indices}))
        with pytest.raises(ValueError):
            score_extra(
                file,
                None,
                {"frames": [None] * 150},
                None,
                [{"mark": 40}, {"mark": 110}],
                10,
            )


def test_signed_errors_keep_short_and_past_separate():
    world()
    pytest.importorskip("frc_world_model.fuel_acceleration")
    from scripts.compare_fuel_acceleration import along_track, error_statistics

    assert along_track((-2, 0), (1, 5), (0.75, 0)) == 25
    assert along_track((0, 1), (1, 5), (10, 4.5)) == -50
    assert along_track((0, 0), (0, 0), (1, 0)) is None
    stats = error_statistics([[5, 4], [2, 2 + 1e-10], [1, 3]], [[4, 3], [-3, 2]])
    assert stats["mean_past_cm"] == [2, 2.5]
    assert stats["signed_cm"] == [0.5, 2.5]
    assert stats["ties"] == stats["wins"] == stats["losses"] == 1
    assert error_statistics([], [])["means"] == []


def test_confirmation_cannot_nominate_a_pickup_or_start_a_map_track():
    world()
    from frc_world_model.fuel_motion import Hit

    from custom_vision.driveway.assisted_scene import AssistedScene

    class Survey:
        outline = ()

        def observation(self, i, uv):
            return Hit(1, 0, 0.02, i)

    scene = AssistedScene(Survey())
    for i in range(4):
        state = scene.update(0.05 * i, [{**ball(350), "motion_confirmed": True}], [])
        assert not state["tracks"]
        assert not any(state["choices"].values())
    for i in range(4, 8):
        state = scene.update(0.05 * i, [ball(350)], [])
    assert state["choices"]["0.5"]
    state = scene.update(0.4, [{**ball(350), "motion_confirmed": True}], [])
    assert state["tracks"] and not any(state["choices"].values())


def test_final_stop_is_retrospective_only_and_needs_an_observed_end():
    world()
    pytest.importorskip("frc_world_model.fuel_acceleration")
    from scripts.compare_fuel_acceleration import final_stop

    f = [{"t": i / 10, "tracks": [{"stop_xy": [1, 0]}]} for i in range(25)]
    before = [{"x": 0.5, "y": 0, "vx": 1, "vy": 0, "drag": 1, "index": 0} for _ in f]
    pts = [(min(1, i / 10), 0) for i in range(len(f))]
    assert final_stop(f, pts[:-1] + [None], before) is None
    assert all("stop_review" not in r for r in f)
    report = final_stop(f, pts, before)
    assert report["paired"] == 10 and report["means_cm"] == [0, 0]
    assert all(r["tracks"] == [{"stop_xy": [1, 0]}] for r in f)
