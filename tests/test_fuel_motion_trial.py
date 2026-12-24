"""Small synthetic cases for the private stationary FUEL experiment."""

import json
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest

from scripts.check_fuel_replay import compare, same_robots

sibling = Path(__file__).resolve().parents[2] / "FRC-World-Model"
if (sibling / "frc_world_model/fuel_motion.py").is_file():
    sys.path.insert(0, str(sibling))
pytest.importorskip("frc_world_model.fuel_motion")
from scripts import train_fuel_motion as motion


def test_whole_crossings_have_disjoint_context():
    assert [r["split"] for r in motion.windows([19, 56, 93], 2, 111)] == [
        "fit",
        "fit",
        "test",
    ]
    for marks in ([18, 56], [19, 55], [19, 56, 94], [56, 19]):
        with pytest.raises(ValueError):
            motion.windows(marks, 1, 111)
    with pytest.raises(ValueError):
        motion.windows([19, 56], 2, 111)


def test_label_proposals_reject_merged_and_ignore_yellow_near_camera():
    image = np.zeros((720, 1280, 3), np.uint8)
    for x, y in [(250, 140), (900, 180), (400, 510)]:
        cv2.circle(image, (x, y), 30, (0, 220, 255), -1)
    l, r = motion.yellow(image)
    assert (l[0] + l[2]) // 2 == 250
    assert (r[1] + r[3]) // 2 == 180
    cv2.line(image, (250, 140), (900, 180), (0, 220, 255), 40)
    with pytest.raises(ValueError, match="two separable"):
        motion.yellow(image)


def test_review_rejects_cross_split_and_changed_calibration(tmp_path, monkeypatch):
    meta = {"frames": [{}] * 74, "mode": "Stationary", "incomplete": False}
    monkeypatch.setattr(motion, "replay", lambda _: (meta, None))
    for file in ["manifest.json", "frames.mjpg", "frames.jsonl"]:
        (tmp_path / file).write_bytes(b"test")
    h = motion.digest(tmp_path / "manifest.json")
    passes = motion.windows([19, 56], 1, 74)
    for p in passes:
        p["boxes"] = {
            str(p["mark"] - 1 + i): [[1, 1, 5, 5], [9, 9, 13, 13]]
            for i in range(-10, 11)
            if abs(i) > 1
        }

    def save():
        (tmp_path / "passes.json").write_text(
            json.dumps({"calibration": h, "video": h, "index": h, "passes": passes})
        )

    save()
    assert motion.checked(tmp_path, tmp_path)[2] == passes
    passes[0]["boxes"]["55"] = [[0, 1, 2, 3], [4, 5, 6, 7]]
    save()
    with pytest.raises(ValueError, match="Pass split"):
        motion.checked(tmp_path, tmp_path)
    (tmp_path / "manifest.json").write_text("changed")
    with pytest.raises(ValueError, match="Recording mismatch"):
        motion.checked(tmp_path, tmp_path)


def test_replay_counts_once_and_excludes_unlabeled_class():
    box = {"label": "fuel", "confidence": 0.7, "bbox_xyxy": [1, 2, 3, 4]}
    robot = {**box, "label": "robot", "confidence": 0.20}
    hits = {"v8": [robot], "candidate": [box, box, robot]}
    row = {"truth": [box], "known": ["fuel"]}
    stats = {
        key: values for label, key, values in compare(row, hits) if label == "fuel"
    }
    assert len(list(compare(row, hits))) == 3
    assert (
        stats["v8"]["fn"] == stats["candidate"]["tp"] == stats["candidate"]["fp"] == 1
    )
    assert stats["change"] == {"recovered": 1, "lost": 0}
    assert same_robots(hits)
    hits["candidate"].pop()
    assert not same_robots(hits)


def test_matching_proposals_ignore_high_confidence_and_other_scales():
    raw = np.zeros((1, 6, 5376), np.float32)
    raw[0, :4, :] = np.array([32, 32, 8, 8])[:, None]
    raw[0, 4, :4] = [0.024, 0.025, 0.249, 0.25]
    raw[0, 4, 4096] = 0.125

    class Transform:
        def restore_boxes(self, rects):
            return rects

    features = motion.anchors(
        lambda _: (raw, np.zeros((5376, 64)), Transform()), None, [[28, 28, 36, 36]]
    )
    np.testing.assert_allclose(features[:, 64], [0.025, 0.249])
    np.testing.assert_allclose(features[:, 65], 1)
