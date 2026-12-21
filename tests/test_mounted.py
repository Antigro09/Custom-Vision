"""Offline detector tests. No recordings, weights or GPU required."""

import json
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from custom_vision.objects import decode_yolo_output, letterbox
from scripts.compare_mounted import same_fuel
from scripts.joint_data import NAMES, digest
from scripts.mounted_review import build
from scripts.train_mounted import (
    HEADS,
    extend_heads,
    features,
    overlaps,
    partition,
    variants,
)


def test_box_quality_and_mirrored_crop():
    frame = np.zeros((80, 100, 3), np.uint8)
    gt = [[0, 0, 20, 20], [80, 60, 90, 70]]
    views = list(variants(frame, gt))
    assert len(views) == 6
    assert views[1][1][0] == [80, 0, 100, 20]
    assert views[2][1][0] == [0, 0, 12.5, 15]
    for img, truth in views:
        assert img.shape == frame.shape
        assert all(0 <= x < r <= 100 and 0 <= y < b <= 80 for x, y, r, b in truth)
    coords = np.array([[0, 0, 20, 20], [0, 0, 10, 20], [30, 30, 31, 31]])
    np.testing.assert_allclose(overlaps(coords, gt), [1, 0.5, 0])
    np.testing.assert_allclose(overlaps(coords, []), 0)


def test_full_grid_boundary_and_background():
    frame = np.zeros((512, 512, 3), np.uint8)
    raw = np.zeros((1, 6, 5376), np.float32)
    indices = [4095, 4096, 5119, 5120, 5375]
    raw[0, 5, indices] = 0.6
    raw[0, :4, 4096] = [12, 12, 8, 8]
    _, mapping = letterbox(frame, 512)
    x = features(
        lambda _: (raw, np.zeros((5376, 64)), mapping), frame, [[8, 8, 16, 16]]
    )
    np.testing.assert_array_equal(x[x[:, 65] > 0, 64], [0, 1, 1, 2, 2])
    assert x[:, 66].sum() == 1
    assert np.count_nonzero(x[:, 65] == 0) > 0


def test_frozen_fuel_logits_can_still_lose_class_selection():
    _, t = letterbox(np.zeros((64, 64, 3), np.uint8), 64)
    raw = np.array([32, 32, 8, 8, 0.6, 0.5], np.float32).reshape(1, 6, 1)
    before = decode_yolo_output(raw, NAMES, t, 0.25, 0.45)
    raw[0, -1] = 0.8
    after = decode_yolo_output(raw, NAMES, t, 0.25, 0.45)
    assert not same_fuel({"v2": before, "v3": after})
    assert same_fuel({"v2": before, "v3": before + after})


def test_robot_only_update():
    onnx = pytest.importorskip("onnx")
    params = []
    for name in HEADS:
        for suffix, shape in [(".weight", (2, 64, 1, 1)), (".bias", (2,))]:
            params.append(
                onnx.numpy_helper.from_array(np.ones(shape, np.float32), name + suffix)
            )
    model = SimpleNamespace(graph=SimpleNamespace(initializer=params))
    update = np.arange(195, dtype=np.float32).reshape(3, 65)
    extend_heads(model, update)
    for i, p in enumerate(params):
        arr = onnx.numpy_helper.to_array(p)
        np.testing.assert_array_equal(arr[:2], 1)
        np.testing.assert_array_equal(
            arr[2].flatten(),
            1 + (update[i // 2, :64] if i % 2 == 0 else update[i // 2, 64:]),
        )
    with pytest.raises(ValueError):
        extend_heads(model, update.T)
    update[0, 0] = np.nan
    with pytest.raises(ValueError):
        extend_heads(model, update)


def test_reject_split_leak(tmp_path, monkeypatch):
    from scripts import train_mounted as tm

    for name in ("joint-v2", "robots-public-v1"):
        p = tmp_path / name
        p.mkdir()
        (p / "manifest.json").write_text("[]")
    for name in ("mounted-v2", "mounted-extra-v2", "mixed-v2"):
        p = tmp_path / name
        p.mkdir()
        (p / "approved.json").write_text("[]")
    monkeypatch.setattr(tm, "TRAIN", ("train",))
    monkeypatch.setattr(tm, "HELD", ("test",))
    for split in ("train", "test"):
        p = tmp_path / split
        p.mkdir()
        entries = []
        for name in ("fit", tm.DEV_GROUP) if split == "train" else ("held",):
            im = np.random.default_rng(2 if name == tm.DEV_GROUP else 1).integers(
                0, 255, (64, 64, 3), dtype=np.uint8
            )
            if name == "held":
                im = cv2.flip(im, 1)
            path = p / (name + ".png")
            assert cv2.imwrite(str(path), im)
            (p / "lab.txt").write_text("")
            entries.append(
                {
                    "split": split,
                    "group": name,
                    "image": path.name,
                    "sha256": digest(path),
                    "source": "fixture",
                    "label": "lab.txt",
                    "label_sha256": digest(p / "lab.txt"),
                }
            )
        (p / "approved.json").write_text(json.dumps(entries))
    with pytest.raises(ValueError, match="Near duplicate"):
        partition(tmp_path)


def test_review_refuses_misleading_totals(tmp_path):
    p = tmp_path / "result"
    p.mkdir()
    assert cv2.imwrite(str(p / "foo.jpg"), np.zeros((10, 10, 3), np.uint8))
    row = {
        "group": "example",
        "size": [10, 10],
        "file": "foo.jpg",
        "known": ["robot"],
        "truth": [],
        "v2": [],
        "v3": [],
    }
    scores = {
        "frames": 1,
        "iou": 0.5,
        "groups": {
            "example": {"robot": {m: {"tp": 0, "fp": 0, "fn": 0} for m in ("v2", "v3")}}
        },
    }
    (p / "frames.json").write_text(json.dumps([row]))
    (p / "scores.json").write_text(json.dumps(scores))
    assert "/*RESULTS*/" not in build(p).read_text()
    scores["groups"]["example"]["robot"]["v3"]["tp"] = 1
    (p / "scores.json").write_text(json.dumps(scores))
    with pytest.raises(ValueError, match="totals"):
        build(p)


def test_guard_at_cutoff_keeps_both_original_scores():
    onnx = pytest.importorskip("onnx")
    ort = pytest.importorskip("onnxruntime")
    from scripts.train_mounted import guard_nodes

    h = onnx.helper
    scores = np.array(
        [[[0.24, 0.25, 0.60, 0.99], [0.1, 0.5, 0.3, 0.99], [0.8, 0.05, 0.9, 0.3]]],
        np.float32,
    )
    graph = h.make_graph(
        guard_nodes("scores"),
        "guard",
        [h.make_tensor_value_info("scores", onnx.TensorProto.FLOAT, [1, 3, 4])],
        [
            h.make_tensor_value_info(k, onnx.TensorProto.FLOAT, [1, 1, 4])
            for k in ("v2_fuel", "selected_robot")
        ],
    )
    m = h.make_model(graph, opset_imports=[h.make_opsetid("", 17)], ir_version=9)
    onnx.checker.check_model(m)
    session = ort.InferenceSession(
        m.SerializeToString(), providers=["CPUExecutionProvider"]
    )
    fuel, robot = session.run(None, {"scores": scores})
    np.testing.assert_array_equal(fuel, scores[:, 0:1])
    np.testing.assert_array_equal(
        robot, np.array([[[0.8, 0.5, 0.3, 0.99]]], np.float32)
    )


def test_no_label_leak_in_positive_replay(tmp_path):
    from scripts.train_recall import additional

    pilot = tmp_path / "robots-public-v1"
    joint = tmp_path / "joint-v2"
    joint.mkdir()
    for folder in ("images", "labels"):
        (pilot / folder / "train").mkdir(parents=True)
    rows = []
    for i in range(8):
        p = pilot / f"images/train/{i}.jpg"
        p.write_bytes(bytes([i]))
        (pilot / f"labels/train/{i}.txt").write_text("0 .5 .5 .8 .8\n")
        rows.append(
            {
                "id": str(i),
                "split": "train" if i < 7 else "test",
                "source": "notes",
                "count": 1,
                "sha256": digest(p),
            }
        )
    (pilot / "manifest.json").write_text(json.dumps(rows))
    (joint / "manifest.json").write_text(json.dumps(rows[:1]))
    kept = list(additional(tmp_path))
    assert {path.stem for path, _, _ in kept} == set("123456")
    assert sum(held for _, _, held in kept) == 1
    assert all(label == ["1 .5 .5 .8 .8"] for _, label, _ in kept)


def test_projections_and_grid_bounds():
    from scripts.train_recall import candidates, projected

    update = np.ones((3, 65), np.float32)
    for gain, bias in candidates():
        assert min(gain) >= 0 and max(gain) <= 1 and max(bias) <= 0.35
        out = projected(update, (gain, bias))
        np.testing.assert_allclose(
            out[:, 64], np.asarray(gain) + np.asarray(bias), atol=1e-6
        )
        np.testing.assert_allclose(out[:, 0], gain)
    np.testing.assert_array_equal(update, 1)


def test_localization_coverage_excludes_fuel_winners():
    from scripts.compare_mounted import coverage

    raw = np.array([32, 32, 8, 8, 0.65, 0.4], np.float32).reshape(1, 6, 1)
    _, mapping = letterbox(np.zeros((64, 64, 3), np.uint8), 64)
    truth = [
        {"label": "robot", "bbox_xyxy": [28, 28, 36, 36]},
        {"label": "robot", "bbox_xyxy": [0, 0, 5, 5]},
    ]
    assert coverage(raw, mapping, truth) == {"robots": 2, "localized": 1, "eligible": 0}
    raw[0, 4] = 0.1
    assert coverage(raw, mapping, truth)["eligible"] == 1


def test_v4_also_requires_fuel_parity():
    row = {
        "v2": [],
        "v3": [],
        "v4": [{"label": "fuel", "bbox_xyxy": [1, 2, 3, 4], "confidence": 0.7}],
    }
    assert not same_fuel(row)
