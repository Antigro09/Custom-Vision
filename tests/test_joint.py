"""Joint supervision, deployment shape, inference and native decoder regression tests."""

from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from custom_vision.config import load_config
from custom_vision.fuel_groups import group_fuel
from custom_vision.objects import ObjectPipeline, decode_yolo_output, letterbox
from scripts.compare_joint import counts
from scripts.export_yolo import validate_raw_head
from scripts.joint_data import NAMES, coverage, labels
from scripts.train_joint import set_supervision


def test_coverage_and_robot_remap(tmp_path):
    p = tmp_path / "label.txt"
    p.write_text("0 .5 .5 .6 .4\n")
    assert labels(p, robot=True) == ["1 .5 .5 .6 .4"]
    assert coverage("data/robotonly--x.jpg") == (0, 1)
    with pytest.raises(ValueError):
        labels(p, known=coverage("robotonly--x.jpg"))
    with pytest.raises(ValueError):
        coverage("unknown.jpg")
    p.write_text("1 .9 .5 .6 .4\n")
    with pytest.raises(ValueError):
        labels(p)


def test_no_gradient_on_unobserved_class_for_both_heads():
    torch = pytest.importorskip("torch")

    def head():
        return SimpleNamespace(nc=2, bce=torch.nn.BCEWithLogitsLoss(reduction="none"))

    criterion = SimpleNamespace(one2many=head(), one2one=head())
    set_supervision(criterion, ["robotonly--a.jpg", "both--b.jpg"], "cpu")
    for loss in (criterion.one2many, criterion.one2one):
        z = torch.zeros((2, 10, 2), requires_grad=True)
        loss.bce(z, torch.zeros_like(z)).sum().backward()
        assert not z.grad[0, :, 0].any()
        assert z.grad[0, :, 1].all() and z.grad[1].all()


def test_only_the_ordered_full_grid_is_valid():
    validate_raw_head({"raw": [1, 6, 5376]}, NAMES, 512, 512, [])
    validate_raw_head({"raw": [1, 6, 3360]}, NAMES, 512, 320, [])
    for h, names, ops in [
        ([1, 6, 256], NAMES, []),
        ([1, 5, 5376], NAMES, []),
        ([1, 6, 5376], NAMES, ["TopK"]),
        ([1, 6, 5376], NAMES[::-1], []),
    ]:
        with pytest.raises(ValueError):
            validate_raw_head({"raw": h}, names, 512, 512, ops)


def test_classwise_overlap_ties_and_no_candidate_cap():
    im = np.zeros((512, 512, 3), np.uint8)
    _, tf = letterbox(im, 512)
    boxes = [
        [16 * (j % 30) + 8, 16 * (j // 30) + 8, 6, 6, 0.81, 0.1] for j in range(400)
    ]
    boxes += [[8, 8, 6, 6, 0.3, 0.93], [8, 8, 6, 6, 0.8, 0.8], [8, 8, 6, 6, 0.01, 0.75]]
    raw = np.ascontiguousarray(np.array(boxes, np.float32).T[None])
    hits = decode_yolo_output(raw, NAMES, tf)
    assert len(hits) == 401 and hits[0]["label"] == "robot"
    raw[0, 5, 0] = -1
    with pytest.raises(ValueError):
        decode_yolo_output(raw, NAMES, tf)


@pytest.mark.parametrize("group", [True, False])
def test_native_joint_is_classwise_and_uncapped(group):
    native = pytest.importorskip("custom_vision._fuel_decode")
    if not getattr(native, "supports_joint", False):
        pytest.skip("Rebuild the native decoder for joint detection")
    _, tf = letterbox(np.zeros((512, 512, 3), np.uint8), 512)
    rows = [
        [8 + (i % 32) * 15, 8 + (i // 32) * 15, 13, 13, 0.85, 0.05] for i in range(512)
    ]
    rows += [
        [8, 8, 13, 13, 0.7, 0.96],
        [8, 8, 13, 13, 0.2, 0.8],
        [8, 8, 13, 13, 0.8, 0.8],
        [8, 8, 13, 13, 0.99, np.nan],
    ]
    raw = np.ascontiguousarray(np.array(rows, np.float32).T[None])
    expected = decode_yolo_output(raw, NAMES, tf)
    if group:
        expected = group_fuel(expected, 512, 512)

    def run(image=None):
        return native.decode(
            raw, "fuel", 512, 512, 1, 1, 0, 0, 0.35, 0.45, group, image, True
        )

    assert run() == expected
    assert run(np.zeros((512, 512, 3), np.uint8)) == [expected[0]]
    raw[0, 5, 0] = -1
    with pytest.raises(ValueError):
        run()


def test_joint_preview_single_forward_and_grouping(tmp_path, monkeypatch):
    config = load_config(Path("config/joint-preview.yaml"))
    assert not config["networktables"]["enabled"]
    settings = config["pipelines"][0]["settings"]
    path = tmp_path / "demo.onnx"
    path.touch()
    settings.update(backend="opencv_onnx", model_path=str(path))
    calls = []

    def forward():
        calls.append(1)
        rows = [
            [30, 30, 20, 20, 0.95, 0.2],
            [49, 30, 20, 20, 0.9, 0.4],
            [30, 30, 20, 20, 0.2, 0.99],
            [350, 80, 40, 40, 0.95, 0.2],
        ]
        return np.asarray(rows, np.float32).T[None]

    def ignore(*args):
        pass

    net = SimpleNamespace(
        setInput=ignore,
        forward=forward,
        setPreferableBackend=ignore,
        setPreferableTarget=ignore,
    )
    monkeypatch.setattr(cv2.dnn, "readNetFromONNX", lambda p: net)
    frame = np.zeros((512, 512, 3), np.uint8)
    out = ObjectPipeline(settings).process(frame)
    assert calls == [1] and len(out) == 3 and out[0]["label"] == "robot"
    assert [d.get("ball_count", 1) for d in out if d["label"] == "fuel"] == [2, 1]
    settings.update(check_fuel_shape=True, refine_small_fuel=True)
    assert ObjectPipeline(settings).process(frame) == out[:1]


def test_metric_matching_is_one_to_one():
    hits = [{"confidence": 0.8, "bbox_xyxy": [1, 2, 3, 6]}] * 2
    result = counts([[1, 2, 3, 6]], hits, (10, 10))
    assert result["tp"] == result["fp"] == result["tall_tp"] == 1
    assert counts([], hits, (10, 10))["alarm"] == 1


def test_class_swaps_and_unsafe_pickup_are_rejected(tmp_path):
    import json

    from custom_vision.fuel_groups import validate_joint_settings

    settings = load_config("config/joint-preview.yaml")["pipelines"][0]["settings"]
    with pytest.raises(ValueError, match="pickup.label"):
        validate_joint_settings(settings, {"label": "robot"})
    for names in (["robot", "fuel"], ["FUEL", "robot "], ["fuel", "Robot"]):
        with pytest.raises(ValueError, match="training order"):
            ObjectPipeline(dict(settings, labels=names))
    model = tmp_path / "demo.engine"
    model.touch()
    settings.update(model_path=str(model))
    manifest = {
        k: settings[k] for k in ("labels", "input_size", "output_format", "task")
    }
    model.with_suffix(".json").write_text(
        json.dumps(dict(manifest, engine_sha256="wrong"))
    )
    with pytest.raises(ValueError, match="digest"):
        ObjectPipeline(settings)
    with pytest.raises(ValueError, match="conflicts"):
        ObjectPipeline(dict(settings, labels=["robot1", "other"]))


def test_mixed_synthesis_avoids_occluding_a_robot():
    import random

    from scripts.joint_data import paste

    im = np.zeros((200, 240, 3), np.uint8)
    robot = ["1 .5 .5 .5 .5"]
    output = paste(im, robot, [np.full((24, 24, 3), 200, np.uint8)], random.Random(1))
    assert output[0] == robot[0] and len(output) > 1
    assert not im[50:150, 60:180].any()
