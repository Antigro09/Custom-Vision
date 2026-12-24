"""Check the single-ball replay without any private recordings."""

import base64
from pathlib import Path
from types import SimpleNamespace

import pytest


@pytest.fixture
def solo(monkeypatch):
    monkeypatch.syspath_prepend(
        str(Path(__file__).resolve().parents[2] / "FRC-World-Model")
    )
    pytest.importorskip("frc_world_model.fuel_acceleration")
    from scripts import forecast_solo

    return forecast_solo


@pytest.fixture
def clip(solo, monkeypatch):
    frames = []
    for i in range(25):
        track = {
            "samples": i + 1,
            "x": 0.5,
            "y": 0,
            "vx": 1,
            "vy": 0,
            "drag": 1,
            "index": 0,
            "future": [[h, 1, 0] for h in solo.HORIZONS],
        }
        frames.append(
            {
                "t": 12 + i / 10,
                "detections": [i],
                "tracks": [track],
                "origin": i != 3,
                "jpg": base64.b64encode(bytes([i])).decode(),
            }
        )
    frames[1]["tracks"] = []
    frames[4]["tracks"][0]["index"] = None
    seen = []

    class Scene:
        def __init__(self, plane, drag):
            self.tracker = SimpleNamespace(drag=drag)

        def update(self, t, detections):
            return {"tracks": frames[detections[0]]["tracks"]}

    def apply(f, tracker, t):
        assert t == f["t"] and "eligible" not in f
        seen.append((tracker.drag, t))
        for tr in f["tracks"]:
            tr.update(
                prior_stop=[0.9, 0],
                stop_xy=[1, 0],
                comparison=[
                    {
                        "before": [1, 0],
                        "target": None,
                        "errors": [None, None],
                        "overshoot": None,
                    }
                    for _ in solo.HORIZONS
                ],
            )

    def cue(jpg, plane):
        assert len(seen) == len(frames)
        return min(1, jpg[0] / 10), 0

    monkeypatch.setattr(solo, "load_clip", lambda *_: (frames, None, "digest"))
    monkeypatch.setattr(solo, "Scene", Scene)
    monkeypatch.setattr(solo, "yellow_center", cue)
    return frames, apply, seen


def test_saved_origins_keep_unpaired_targets_out_of_track_scores(solo, clip):
    _, apply, seen = clip
    frames, digest, stop = solo.solo_frames(Path("clip.jsonl"), None, apply)
    assert digest == "digest"
    assert seen[0] == (0.65, 12)
    assert frames[0]["sourceFrame"] == 1 and frames[-1]["sourceFrame"] == 25
    assert all(f["segment"] == 0 and f["passNumber"] is None for f in frames)
    assert frames[5]["sourceTime"] == 12.5 and frames[5]["t"] == 0.5
    # A saved moving origin can have no current track or too little history.
    assert frames[0]["eligible"] == frames[1]["eligible"] == [True] * 4
    assert all(c["target"] is None for c in frames[0]["tracks"][0]["comparison"])
    assert frames[3]["eligible"] == [False] * 4
    assert frames[-1]["eligible"] == [False] * 4
    assert frames[19]["eligible"] == [True, True, True, False]
    # Preserve the old forecast mask through a missed detection. The direct
    # stop metric, however, excludes that frame and uses the prior actual stop.
    record = frames[4]["tracks"][0]["comparison"][0]
    assert record["target"] == pytest.approx([0.56, 0])
    assert record["errors"] == [None, None] and record["overshoot"] is None
    assert "stop_review" not in frames[4]
    assert stop["paired"] == 8
    assert stop["means_cm"] == pytest.approx([10, 0])


def test_directory_uses_manifest_drag_and_frozen_moving_mask(solo, clip, tmp_path):
    frames, apply, seen = clip
    for f in frames:
        f["origin"] = None
    (tmp_path / "manifest.json").write_text('{"drag": 0.3}')
    frames, _, _ = solo.solo_frames(tmp_path, None, apply)
    assert seen[0] == (0.3, 12)
    assert frames[0]["eligible"] == [False] * 4
    assert frames[3]["eligible"] == [True] * 4


def test_rejects_changed_association_before_forecasting(solo, clip):
    frames, apply, seen = clip
    frames[0]["detections"] = [1]
    with pytest.raises(ValueError, match="Track association changed"):
        solo.solo_frames(Path("clip.jsonl"), None, apply)
    assert not seen


def test_absent_prior_stop_never_substitutes_legacy_estimate(solo, clip):
    _, apply, _ = clip

    def no_stop(f, tracker, t):
        apply(f, tracker, t)
        for tr in f["tracks"]:
            tr["prior_stop"] = None

    frames, _, stop = solo.solo_frames(Path("clip.jsonl"), None, no_stop)
    assert stop is None
    assert all("stop_review" not in f for f in frames)
