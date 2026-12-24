"""Cold frames must match each model's own output, even when FUEL scores differ."""

from pathlib import Path

import numpy as np
import pytest

from custom_vision.driveway.assist import TrackAssist
from scripts import check_fuel_replay as replay


@pytest.fixture
def pair(monkeypatch):
    original = np.zeros((1, 6, 5376), np.float32)
    original[0, :, 0] = [100, 200, 20, 20, 0.10, 0.01]
    original[0, :, 1] = [200, 200, 40, 40, 0.03, 0.80]
    original[0, :, 2] = [350, 200, 40, 40, 0.03, 0.20]
    trial = original.copy()
    trial[0, 4, 0] = 0.45

    def load(path, labels, *, raw):
        assert labels == ["fuel", "robot"] and raw
        return lambda batch, trans: original if path == replay.BASE else trial

    monkeypatch.setattr(replay, "digest", lambda p: replay.BASE_SHA)
    monkeypatch.setattr(replay, "load_engine", load)
    monkeypatch.setattr(
        replay, "read_image", lambda r: np.zeros((512, 512, 3), np.uint8)
    )
    rows = [{"known": ["fuel", "robot"], "truth": [], "group": "sample"}]
    return trial, lambda: replay.run(Path("trial"), rows, check_cold=True)


def test_each_cold_model_keeps_its_own_boxes(pair):
    _, run = pair
    result = run()
    assert result["cold_matches_v8"] == result["cold_matches_candidate"] == 1
    assert result["scores"]["fuel"]["v8"]["fp"] == 0
    assert result["scores"]["fuel"]["candidate"]["fp"] == 1
    assert result["parity"]["passed"]


def test_cold_check_catches_mutation_only_on_fine_tune(pair, monkeypatch):
    _, run = pair
    update = TrackAssist.update

    def mutate(self, t, strong, weak):
        if any(d["label"] == "fuel" for d in strong):
            strong[0]["bbox_xyxy"][0] += 1
        return update(self, t, strong, weak)

    monkeypatch.setattr(TrackAssist, "update", mutate)
    with pytest.raises(ValueError, match="candidate on image 0"):
        run()


def test_robot_scores_alone_do_not_establish_parity(pair):
    trial, run = pair
    # Raise FUEL enough to take over both a strong and a weak robot anchor.
    trial[0, 4, 1:3] = 0.9
    parity = run()["parity"]
    assert not parity["passed"]
    assert parity["raw_robot_differences"] == []
    assert (
        parity["weak_robot_differences"] == parity["decoded_robot_differences"] == [0]
    )
