"""Offline scoring with synthetic stationary observations only."""

from copy import deepcopy
from pathlib import Path

import pytest


@pytest.fixture
def scoring(monkeypatch):
    monkeypatch.syspath_prepend(
        str(Path(__file__).resolve().parents[2] / "FRC-World-Model")
    )
    pytest.importorskip("frc_world_model.fuel_forecast")
    from scripts import compare_fuel_forecasts

    return compare_fuel_forecasts


class Plane:
    def contains(self, uv):
        return True

    def project(self, x, y):
        return [x / 100, y / 100]


def test_two_tracks_use_opposite_centers_only_for_through_crossings(scoring):
    frames = [
        {
            "sourceTime": i / 20,
            "offset": i - 10,
            "tracks": [],
            "detections": [{"center": (100, 60)}, {"center": (200, 60)}],
        }
        for i in range(21)
    ]
    points = [[(100, 60), (200, 60)] for _ in frames]
    a, b = (
        {"index": idx, "samples": 4, "prior_velocity": [1 - 2 * idx, 0]}
        for idx in range(2)
    )
    frames[0]["tracks"] = [a, b]

    def targets(dt, through_only=False):
        return [
            q
            for _, _, q in scoring.crossing_targets(
                frames, points, Plane(), dt, through_only=through_only
            )
        ]

    assert targets(1, True) == [[2, 0.6], [1, 0.6]]
    assert not targets(0.16, True)
    assert targets(0.16) == [[1, 0.6], [2, 0.6]]
    assert not targets(0.5)  # inside the overlap
    points[19] = [(100, 60), (125, 60)]
    assert not targets(1, True)
    points[19] = points[20]
    a["index"] = None
    assert targets(1, True) == [[1, 0.6]]
    frames[0]["tracks"].append(dict(b))
    assert not targets(1, True)  # ambiguous ID


def test_dual_forecast_keeps_association_private_and_excludes_weak_pickups(scoring):
    from frc_world_model.fuel_motion import FuelTracker, Hit

    tracker = FuelTracker()
    for i in range(9):
        t = i / 20
        state = tracker.step(t, [Hit(1 + t, 0, 0.02, 0), Hit(2 - t, 1, 0.02, 1)])
    f = {
        "tracks": state,
        "detections": [{"assisted": True}, {}],
        "eligible": [0, 0, 0, 2],
    }
    prior = deepcopy(tracker.tracks)
    scoring.apply_pair(f, tracker, t)
    assert prior == tracker.tracks
    assert [r["id"] for r in f["tracks"]] == [1, 2]
    assert all(
        all(1 not in c["ids"] for c in options) for options in f["choices"].values()
    )
    for tr in f["tracks"]:
        cell = tr["comparison"][-1]
        assert cell["target"] is None and cell["overshoot"] is None
        cell["target"] = [1, 0]
        cell["before"] = [1.10, 0]
        tr["future"][-1][1:3] = [0.96, 0.03]
    rows = scoring.summarize([f])
    assert rows[0]["paired"] == 0 and not rows[0]["means"]
    row = rows[-1]
    assert row["paired"] == row["wins"] == 2
    assert row["means"] == pytest.approx([10, 5])
    assert row["mean_past_cm"] == pytest.approx([5, 2])
    assert row["mean_short_cm"] == pytest.approx([5, 2])
    assert "Current" in scoring.inspector([f], "Synthetic", rows)
