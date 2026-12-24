"""Tests of the paired replay protocol without private footage."""

from pathlib import Path
from types import SimpleNamespace

import pytest


@pytest.fixture
def review(monkeypatch):
    monkeypatch.syspath_prepend(
        str(Path(__file__).resolve().parents[2] / "FRC-World-Model")
    )
    pytest.importorskip("frc_world_model.fuel_contact")
    from scripts import compare_fuel_contacts

    return compare_fuel_contacts


def test_pair_by_box_even_if_track_ids_swap(review):
    def record(key, index):
        return {
            "id": key,
            "index": index,
            "x": key,
            "y": 0,
            "vx": key,
            "vy": 0,
            "acceleration": -0.2,
            "future": [[t, key, 0, 0.1] for t in review.HORIZONS],
        }

    old = [record(1, 0), record(2, 1), record(3, None)]
    new = [record(1, 1), record(2, 0), record(3, None), record(4, 2)]
    f = {}
    review._pair(f, old, new)
    assert [r["prior_id"] for r in f["tracks"]] == [2, 1, None, None]
    assert new[0]["comparison"][0]["before"] == [2, 0]
    assert new[2]["comparison"][0]["before"] is None
    assert all(point["target"] is None for r in new for point in r["comparison"])


def test_labels_exclude_ambiguous_and_missing_centers(review):
    path = [[10, 50, 70], [20, 150, 70]]
    plane = SimpleNamespace(hit=lambda i, d: SimpleNamespace(x=i, y=2))
    frame = {"detections": [{"center": [101, 70]}]}
    assert review._label(path, 15, frame, plane) == (0, (0, 2))
    assert review._label(path, 9, frame, plane) is None
    assert review._label(path, 20, frame, plane) is None
    frame["detections"].append({"center": [90, 70]})
    assert review._label(path, 15, frame, plane) is None
    assert review._label([], 15, frame, plane) is None


def test_overlapping_calibration_and_check_windows_forbidden(review, tmp_path):
    marks = tmp_path / "marks.json"
    marks.write_text('[["free-check","rolls02",80,[]],["free-dev","rolls02",134,[]]]')
    with pytest.raises(ValueError, match="Overlapping excerpts"):
        review.run(tmp_path, marks, tmp_path / "review", dev=True)
