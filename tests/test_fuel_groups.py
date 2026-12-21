"""Cluster geometry, uncapped candidate flow and native/portable parity."""
import itertools
import time

import cv2
import numpy as np
import pytest

from custom_vision.fuel_groups import early_grouping, group_fuel
from custom_vision.java_stream import HEADER, encode
from custom_vision.objects import ObjectPipeline, decode_yolo_output, letterbox
from custom_vision.overlay import annotate
from scripts.benchmark_clusters import CASES, scene


def numeric_fuel(x, y, size=20., label="fuel", score=.8):
    return dict(label=label, class_id=0, confidence=score, center=[x, y],
                bbox_xyxy=[x-size/2, y-size/2, x+size/2, y+size/2])


def test_groups_are_local_transitive_and_preserve_singletons():
    values = [numeric_fuel(x, 100., score=c) for x, c in [(24., .7), (48., .8), (72., .9)]]
    extras = [numeric_fuel(115., 100.), numeric_fuel(50., 100., 6.), numeric_fuel(36., 100., label="robot")]
    for order in itertools.permutations(values):
        grouped = group_fuel(list(order) + extras, 150, 200)
        assert len(grouped) == 4 and grouped[1:] == extras
        assert grouped[0]["ball_count"] == 3 and grouped[0]["confidence"] == .9
        assert grouped[0]["bbox_xyxy"] == [14., 90., 82., 110.]
        assert grouped[0]["center"] == [48., 100.]
        assert "robot_relative" not in grouped[0]
    assert all("ball_count" not in v for v in values)


def test_mixed_scene_has_two_clusters_and_four_stray_boxes():
    image, truth = scene(next(c for c in CASES if c[0] == "mixed"))
    labels = [dict(label="fuel", bbox_xyxy=b, confidence=.89) for b in truth]
    groups = group_fuel(labels, 1280, 720)
    assert [d.get("ball_count", 1) for d in groups] == [12, 6, 1, 1, 1, 1]
    assert not np.array_equal(annotate(image, groups), image)
    assert all(0 <= x0 < x1 < 1280 and 0 <= y0 < y1 < 720 for x0, y0, x1, y1 in truth)


def test_geometry_and_stereo_keep_individual_boxes_until_preview():
    config = dict(settings=dict(group_fuel=True))
    assert early_grouping(config)
    for more in (dict(geometry={"target_height_m": 0.}), dict(pickup={"mode": "metric"}),
                 dict(camera={"stereo": {}}), dict(settings=dict(group_fuel=True, task="segment"))):
        assert not early_grouping({**config, **more})


def test_legacy_limit_does_not_truncate_color_pipeline_or_clusters():
    image = np.zeros((500, 500, 3), np.uint8)
    for x, y in itertools.product(range(25, 500, 50), repeat=2):
        cv2.circle(image, (x, y), 10, (0, 220, 250), -1)
    for group in (False, True):
        pipe = ObjectPipeline(dict(backend="hsv", label="fuel", max_detections=1, group_fuel=group,
                                   hsv_lower=[16, 90, 75], hsv_upper=[40, 255, 255], min_area_px=60))
        assert len(pipe.process(image)) == 100


def test_no_early_proposal_cap_yields_lower_score_isolated_box():
    _, tx = letterbox(np.zeros((720, 1280, 3), np.uint8), (512, 320))
    raw = np.repeat(np.array([100, 100, 10, 10, .91], np.float32)[None, :, None], 5376, axis=2)
    raw[0, :, -1] = [450, 250, 10, 10, .52]
    result = decode_yolo_output(raw, ["fuel"], tx, .50)
    assert len(result) == 2 and result[-1]["confidence"] == pytest.approx(.52)


@pytest.mark.parametrize("height,network", [(720, 320), (800, 320), (720, 512), (800, 512)])
def test_native_decoder_matches_reference_bit_for_bit(height, network):
    decode = pytest.importorskip("custom_vision._fuel_decode").decode
    _, tx = letterbox(np.zeros((height, 1280, 3), np.uint8), (512, network))
    rng = np.random.default_rng(1086 + height + network)

    def native(output, group=False):
        return decode(output, "fuel", tx.original_width, tx.original_height, tx.scale_x,
                      tx.scale_y, tx.pad_left, tx.pad_top, .50, .45, group)

    for n in (0, 1, 31, 100, 256, 3360, 5376):
        raw = rng.uniform(-19, 540, size=(1, 5, n)).astype(np.float32)
        raw[:, 2:4] *= .10
        raw[:, 4] = rng.choice([.1, .499, .5, .75, .75, .95], n)
        if n >= 31:
            raw[0, 4, 400:] = .2
            raw[0, :, -1] = [465, 221, 32, 19, .81]
            raw[0, 1, 0] = np.nan
            raw[0, 1, 1] = np.inf
            raw[0, 4, 2] = np.nan
            raw[0, :, 3] = raw[0, :, -1]
        reference = decode_yolo_output(raw, ["fuel"], tx, .50)
        assert native(raw) == reference
        assert native(raw, True) == group_fuel(reference, 1280, height)
    raw[0, 4, -1] = 1.3
    with pytest.raises(ValueError):
        native(raw)
    with pytest.raises((ValueError, TypeError)):
        native(raw.transpose(0, 2, 1))


def test_aggregate_wire_has_explicit_count_and_rejects_fabricated_track():
    stamp = time.monotonic_ns()//1000
    d = dict(numeric_fuel(50, 50), ball_count=100)
    data = dict(type="object", pipeline="fuel", boot_id="camera", frame_id=5, packet_seq=3,
                connected=True, capture_monotonic_us=stamp, frame_size=[640,480],
                latency_ms=2., detections=[d])
    wire = encode(data, 77, 9)
    assert HEADER.unpack_from(wire)[0] == b"CV02"
    assert int.from_bytes(wire[HEADER.size:HEADER.size+4], "little") == 1
    assert int.from_bytes(wire[-4:], "little") == 100
    target = dict(detection_index=0, valid=True, observed=True, track_id=123,
                  method="rectified_stereo_depth", capture_monotonic_us=stamp)
    data["objects"] = dict(valid=True, targets=[target])
    with pytest.raises(ValueError, match="metric track"):
        encode(data, 77, 9)
    data.pop("objects")
    for count in (False, -1, 0, 2.5, 1 << 32):
        d["ball_count"] = count
        with pytest.raises(ValueError, match="member count"):
            encode(data, 77, 9)
