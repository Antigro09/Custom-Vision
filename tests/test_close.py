"""V6 data boundaries, folded logits, paired comparison and replay integrity."""

import json
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from scripts.close_audit import perspective, screen
from scripts.close_data import examples
from scripts.close_patches import compose
from scripts.close_viewer import load
from scripts.compare_close import fuel, paired
from scripts.joint_data import digest
from scripts.robot_features import widths
from scripts.robot_fit import corrections, guarded_output
from scripts.train_close import calibrate
from scripts.train_mounted import HEADS


def test_mirrored_or_repeated_training_view_rejected(tmp_path):
    im = np.random.default_rng(58).integers(0, 256, (60, 120, 3), dtype=np.uint8)
    p = tmp_path / "camera.png"
    q = tmp_path / "flipped.png"
    cv2.imwrite(str(p), im)
    cv2.imwrite(str(q), cv2.flip(im, 1))
    prior = set()
    assert screen([p], prior) == 1
    with pytest.raises(ValueError, match="mirrored"):
        screen([q], prior)
    with pytest.raises(ValueError, match="mirrored"):
        screen([p, p], set())


@pytest.mark.parametrize(
    "row", ["1 0.0 0.3 0.6 0.4", "0 0.5 0.5 0.5 0.5", "1 nan .4 .1 .3"]
)
def test_invalid_review_rejected(tmp_path, row):
    file = tmp_path / "a.jpg"
    file.write_bytes(b"a")
    (tmp_path / "index.json").write_text(
        json.dumps(
            [
                {
                    "file": file.name,
                    "sha256": digest(file),
                    "rows": [row],
                    "group": "train",
                }
            ]
        )
    )
    with pytest.raises(ValueError, match="Invalid robot"):
        list(examples(tmp_path))


def test_cutout_is_repeatable_and_clipped():
    im = np.zeros((140, 240, 3), np.uint8)
    source = np.full((42, 99, 4), 255, np.uint8)
    for seed in range(10):

        def create(seed=seed):
            return compose(im, [source], np.random.default_rng(seed), seed)

        frame, box = create()
        assert np.array_equal(frame, create()[0])
        x, y, a, b = box[0]
        assert 0 <= x < a <= frame.shape[1] and 0 <= y < b <= frame.shape[0]
        assert frame[y:b, x:a].mean() > 50


def test_panorama_center_and_wrap():
    im = np.zeros((90, 180, 3), np.uint8)
    im[:, 83:97, 1] = 220
    im[:, :10, 0] = im[:, -10:, 0] = 133
    assert perspective(im, 0, pitch=0)[180, 320, 1] == 220
    assert perspective(im, 180, pitch=0)[180, 320, 0] == 133


def test_paired_loss_gain_and_incomplete_labels():
    a = {"label": "robot", "bbox_xyxy": [2, 2, 52, 52], "confidence": 0.88}
    b = {**a, "bbox_xyxy": [62, 62, 94, 94]}
    row = {
        "known": ["robot"],
        "size": [100, 100],
        "truth": [a, b],
        "v5": [a, a],
        "v6": [b],
    }
    results = paired([row, {**row, "known": ["fuel"]}], "robot", ["v5", "v6"])
    assert results["models"]["v6"]["frames"] == 1
    assert results["models"]["v5"]["fp"] == 1
    assert results["change"]["v6"] == {"lost": 1, "recovered": 1}
    assert results["models"]["v6"]["large_tp"] == 0
    ball = {**b, "label": "fuel"}
    assert fuel([ball, a]) == fuel([b, ball])
    assert fuel([ball]) != fuel([{**ball, "confidence": 0.87}])


def test_changed_replay_rejected(tmp_path):
    (tmp_path / "scores.json").write_text('{"frames_sha256":"wrong"}')
    (tmp_path / "frames.json").write_text("[]")
    with pytest.raises(ValueError, match="Changed predictions"):
        load(tmp_path)


def test_calibration_matches_unfolded_expression():
    onnx = pytest.importorskip("onnx")
    rng = np.random.default_rng(6019)
    weights = {"prior": np.zeros(3, np.float32), "taps": np.arange(5)}
    arrays = []
    params = []
    expected = []
    for i in range(3):
        d = sum(widths(i))
        for k, shape in zip("wbvc", [(1, d), (1,), (1, 1), (1,)], strict=True):
            weights[f"p{i}_{k}"] = np.zeros(shape, np.float32)
        x = rng.normal(0, 1, (64, d)).astype("f")
        arrays.append(x)
        w = rng.normal(0, 0.3, (2, 64, 1, 1)).astype("f")
        b = np.array([0, -2], np.float32)
        for k, a in [("weight", w), ("bias", b)]:
            params.append(onnx.numpy_helper.from_array(a, name=HEADS[i] + "." + k))
        if i == 1:
            w = rng.normal(0, 0.4, (4, 16, 1, 1)).astype("f")
            b = np.array([3, 1, 3, 2], np.float32)
            for k, a in [("weight", w), ("bias", b)]:
                params.append(
                    onnx.numpy_helper.from_array(a, name="model.23.cv2.1.2." + k)
                )
            q = x[:, -32:-16] @ w[:, :, 0, 0].T + b
            z = 0.6 * (q[:, 0] + q[:, 2] - 2 * (q[:, 1] + q[:, 3]))
        else:
            z = (x[:, -96:-32] @ w[1, :, 0, 0] + b[1] + 5) / 4

        def silu(v):
            return v / (1 + np.exp(-np.clip(v, -70, 70)))

        expected.extend((0.26, 0.6, 0.6)[i] * (silu(10 * z) - silu(10 * z - 10)) / 10)
    m = SimpleNamespace(graph=SimpleNamespace(initializer=params))
    score = corrections(calibrate(weights, m), arrays)
    np.testing.assert_allclose(score, expected, atol=3e-6)
    raw = np.ones((6, 5376), np.float32)
    raw[4] = 0.25
    assert np.array_equal(guarded_output(raw, np.ones(5376))[0], raw)


def test_report_recomputes_pairing_and_requires_both_app_modes(tmp_path):
    from scripts.close_report import verify
    from scripts.compare_close import REF_HASH, score

    ids = {"v5": "a", "v6": "b"}
    row = {
        "size": [8, 8],
        "known": ["robot"],
        "truth": [],
        "v5": [],
        "v6": [],
        "sha256": "f",
        "group": "bare-base-v5",
        "same_raw": True,
        "same_fuel": True,
    }
    frames = tmp_path / "frames.json"
    frames.write_text(json.dumps([row]))
    info = {
        "sha256": ids,
        "frames": 1,
        "frames_sha256": digest(frames),
        "reference": REF_HASH,
        "confidence": 0.25,
        "nms": 0.45,
        "iou": 0.5,
        "panels": score([row], ids),
        "desktop_ms": {},
    }
    (tmp_path / "scores.json").write_text(json.dumps(info))
    for suffix in ("", "-grouped"):
        result = {
            "model_sha256": "b",
            "reference_sha256": digest(frames),
            "frames": 1,
            "group_fuel": bool(suffix),
            "matched_frames": 1,
            "different_frames": [],
            "totals": {},
        }
        path = tmp_path / f"runtime-v6-opencv_onnx{suffix}.json"
        path.write_text(json.dumps(result))
    assert verify(tmp_path, ids, [(None, row)])["opencv"]["grouped"]["matched"] == 1
    with pytest.raises(ValueError, match="Frame drift"):
        verify(tmp_path, ids, [(None, {**row, "known": ["fuel"]})])
    path.write_text(json.dumps({**result, "matched_frames": 0}))
    with pytest.raises(ValueError, match="Runtime"):
        verify(tmp_path, ids, [(None, row)])
