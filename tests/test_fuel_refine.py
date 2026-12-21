"""An optional second look never converts weak raw candidates directly into objects."""
import cv2
import numpy as np
import pytest
import yaml

from custom_vision import fuel_refine as refine
from custom_vision.config import load_config
from custom_vision.objects import LetterboxTransform, ObjectPipeline


FRAME = np.zeros((720, 1280, 3), np.uint8)
TRANSFORM = LetterboxTransform(1280, 720, .4, .4, 0, 16, 512, 320)
SETTINGS = dict(backend="opencv_onnx", labels=["fuel"], task="detect", output_format="yolov8_raw",
                input_size=[512, 320], group_fuel=True, refine_small_fuel=True, confidence_threshold=.5)


def proposals(x, y, score=.10):
    return np.array([[[x+10*i, y+10*j, 10, 10, score] for i in range(4) for j in range(3)]],
                    dtype=np.float32).transpose(0, 2, 1).copy()


def hit(x0, y0, x1, y1, members=4, score=.90):
    return dict(label="fuel", confidence=score, ball_count=members, bbox_xyxy=[x0, y0, x1, y1])


def test_crops_cover_only_coherent_proposals_and_dont_observe_padding():
    r = np.concatenate((proposals(60, 91), proposals(385, 191)), axis=2)
    assert len(refine.regions(r, TRANSFORM)) == 2
    for invalid in (proposals(60, 91, .01), proposals(30, -10), proposals(500, 10)):
        assert not refine.regions(invalid, TRANSFORM)
    for i, value in enumerate((50., 100., 20., np.nan, np.nan)):
        broken = proposals(60, 91)
        broken[0, i] = value
        assert not refine.regions(broken, TRANSFORM)
    # A single wide cluster offers no useful enlargement.
    assert refine.pack(FRAME, [refine.Region(0, 0, 1280, 720)], TRANSFORM) == (None, [])


def test_compiled_gate_and_portable_proposals_agree(monkeypatch):
    if refine.may_have_cluster is None:
        pytest.skip("Build the optional native decoder first")
    options = [proposals(20, 70, p) for p in (.039, .04, .4, .9)]
    options.append(proposals(200, 200)[:, :, :3].copy())
    results = [refine.regions(r, TRANSFORM) for r in options]
    monkeypatch.setattr(refine, "may_have_cluster", None)
    assert results == [refine.regions(r, TRANSFORM) for r in options]
    assert not results[0] and results[1] and not results[-1]


def test_crop_must_be_confirmed_inside_one_tile_and_cannot_erase_nearby_targets():
    tiles = [refine.Tile(refine.Region(64, 100, 320, 420), refine.Region(0, 0, 256, 320))]
    close, stray = hit(80, 201, 101, 221, 1), hit(600, 340, 631, 381, 1)
    candidate = hit(10, 90, 112, 164)
    out = refine.merge([close, stray], tiles, [candidate], TRANSFORM)
    assert len(out) == 2 and stray in out and close not in out
    group = next(i for i in out if i is not stray)
    assert group["center"] == [125., 227.] and group["bbox_xyxy"] == [74., 190., 176., 264.]
    assert group["area_fraction"] == pytest.approx(102*74/(1280*720))
    for bad in (hit(12, 90, 260, 140), hit(10, 90, 110, 144, 2),
                hit(10, 90, 110, 144, score=.65)):
        assert refine.merge([close], tiles, [bad], TRANSFORM) == [close]
    for conflict in (hit(45, 200, 110, 260, 1), hit(81, 213, 157, 234, 5)):
        assert refine.merge([conflict], tiles, [candidate], TRANSFORM) == [conflict]


def test_one_extra_forward_for_two_distinct_piles_and_no_extra_for_a_stray(tmp_path, monkeypatch):
    class Model:
        def setPreferableBackend(self, backend): pass
        def setPreferableTarget(self, target): pass
        def setInput(self, tensor): assert tensor.shape == (1, 3, 320, 512)
        def forward(self): return next(outputs)

    model_file = tmp_path / "model.onnx"
    model_file.touch()
    monkeypatch.setattr(cv2.dnn, "readNetFromONNX", lambda *_: Model())
    base = np.concatenate((proposals(60, 91), proposals(385, 191)), axis=2)
    zoom = np.concatenate((proposals(101, 140, .92), proposals(360, 160, .95)), axis=2)
    stray = proposals(10, 20, .92)[:, :, :1]
    outputs = iter([base, zoom, stray, base, zoom*0])
    pipeline = ObjectPipeline(dict(SETTINGS, model_path=str(model_file)))
    result = pipeline.process(FRAME)
    assert [x["ball_count"] for x in result] == [12, 12]
    assert result[0]["center"][0] > 900 and result[1]["center"][0] < 250
    assert pipeline.last_timings["refine_regions"] == 2 and pipeline.last_timings["extra_fuel"] == 24
    assert len(pipeline.process(FRAME)) == 1 and not pipeline.last_timings["refine_regions"]
    assert pipeline.process(FRAME) == []
    assert next(outputs, None) is None


@pytest.mark.parametrize("incompatible", [
    {"task": "segment"}, {"labels": ["robot"]}, {"group_fuel": False},
    {"output_format": "yolo26_end2end"}, {"backend": "hsv"}, {"allowed_class_ids": []},
    {"refine_small_fuel": 1},
])
def test_refinement_requires_the_raw_single_class_model(incompatible):
    with pytest.raises(ValueError, match="refine_small_fuel"):
        ObjectPipeline({**SETTINGS, **incompatible})


def test_refinement_is_incompatible_with_per_ball_metric_geometry(tmp_path):
    from pathlib import Path
    data = yaml.safe_load(Path("config/jetson-brio.yaml").read_text())
    obj = data["pipelines"][-1]
    obj["settings"]["refine_small_fuel"] = True
    path = tmp_path/"test.yaml"
    path.write_text(yaml.safe_dump(data))
    load_config(path)
    obj["geometry"] = {"target_height_m": .07}
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match="refine_small_fuel"):
        load_config(path)


def test_weak_signal_requires_color_agreement_and_still_needs_a_confirmed_group():
    weak = proposals(211, 140, .006)
    assert not refine.regions(weak, TRANSFORM)
    assert not refine.regions(weak, TRANSFORM, FRAME)
    red = FRAME.copy()
    red[:, :, 2] = 220
    assert not refine.regions(weak, TRANSFORM, red)
    yellow = FRAME.copy()
    yellow[:, :, 1:] = (150, 190)
    rects = refine.regions(weak, TRANSFORM, yellow)
    assert len(rects) == 1
    # Magnifying a blur beyond its source resolution can split one ball.
    view, tiles = refine.pack(yellow, rects, TRANSFORM)
    assert view.shape == (320, 512, 3)
    assert tiles[0].crop.right - tiles[0].crop.left == 504
    assert not refine.merge([], tiles, [], TRANSFORM)
    assert not refine.merge([], tiles, [hit(10, 25, 90, 106, score=.54)], TRANSFORM)


def test_yellow_check_needs_fill_and_rejects_a_slanted_stroke():
    from custom_vision.fuel_groups import plausible_fuel
    frame = np.zeros((96, 96, 3), np.uint8)
    box = [8., 8., 88., 88.]
    assert not plausible_fuel(frame, box)
    frame.fill(255)
    assert not plausible_fuel(frame, box)
    frame.fill(0)
    cv2.ellipse(frame,(48,48),(48,15),45,0,360,(15,190,220),-1)
    assert not plausible_fuel(frame, box)
    cv2.circle(frame,(48,48),40,(14,105,118),-1)
    cv2.circle(frame,(45,41),8,(255,255,255),-1)
    assert plausible_fuel(frame, box)


def test_color_check_native_parity_across_scales_and_edges():
    from custom_vision.fuel_groups import plausible_fuel
    native = pytest.importorskip('custom_vision._fuel_decode')
    rng = np.random.default_rng(1086)
    im = np.zeros((120, 160, 3), np.uint8)
    for _ in range(180):
        im[:] = 0
        color = tuple(map(int, rng.integers([0,80,120],[98,234,256])))
        center = tuple(map(int,rng.integers([0,0],[160,120])))
        axes = tuple(map(int, rng.integers([4,4],[36,36])))
        cv2.ellipse(im,center,axes,int(rng.integers(0,180)),0,360,color,-1)
        raw = np.array([*center,axes[0]*2,axes[1]*2,.80],np.float32).reshape(1,5,1)
        args = raw,"fuel",160,120,1.,1.,0,0,.50,.45,True
        before = native.decode(*args)
        assert native.decode(*args,im) == [d for d in before if plausible_fuel(im,d['bbox_xyxy'])]
    for invalid in (im[:100], im[:,::2], im[:,:,0], im.astype(np.float32)):
        with pytest.raises((TypeError,ValueError)):
            native.decode(*args,invalid)
