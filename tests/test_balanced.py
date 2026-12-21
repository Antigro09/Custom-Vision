"""V5 data boundaries, shared inference graph and matched replay. No private media."""

import json
from dataclasses import replace

import numpy as np
import pytest

from custom_vision.objects import letterbox
from scripts.compare_mounted import same_fuel
from scripts.joint_data import digest
from scripts.mounted_report import paired
from scripts.robot_export import apply_head, combine, validate
from scripts.robot_features import (
    LEVELS,
    augment_mount,
    check_index,
    key_for,
    targets,
    widths,
)
from scripts.robot_fit import (
    Recipe,
    batch_rows,
    corrections,
    entries,
    fit,
    guarded_output,
    original_logits,
    prior_weights,
    selected,
    target_statistics,
)
from scripts.train_mounted import HEADS


def test_overlap_assignment_is_local_to_each_robot():
    _, t = letterbox(np.zeros((256, 512, 3), np.uint8), 512)
    raw = np.zeros((1, 6, 4), np.float32)
    raw[0, :4] = np.array(
        [[20, 20, 220, 490], [148, 148, 148, 180], [20, 10, 20, 5], [20, 20, 20, 5]]
    )
    q, k = targets(raw, t, [[10, 10, 30, 30], [210, 10, 230, 30]])
    np.testing.assert_allclose(q, [1, 0.5, 1, 0])
    np.testing.assert_array_equal(k, [0, 0, 1, -1])
    peak, density = target_statistics(q, k)
    np.testing.assert_allclose(peak, [1, 1, 1, 0])
    assert density[0] == density[1] > density[2] and density[3] == 1
    empty, unassigned = targets(raw, t, [])
    assert not empty.any() and (unassigned == -1).all()


def test_fit_respects_stride_edges_and_fuel_guard():
    raw = np.zeros((6, 6), np.float32)
    raw[4] = [0.25, 0.249, 0.8, 0, 0.2, 0.26]
    item = {
        "idx": np.array([0, 4095, 4096, 5119, 5120, 5375]),
        "raw": raw,
        "quality": np.ones(6, np.float32),
        "assignment": np.zeros(6, np.int32),
        "p0": np.array([[0.0], [1.0]]),
        "p1": np.array([[2.0], [3.0]]),
        "p2": np.array([[4.0], [5.0]]),
    }
    for i, want in enumerate([1, 3, 4]):
        feats, meta = batch_rows(item, True, i, 9)
        assert feats.dtype == np.float16
        assert feats.tolist() == [[want]]
        assert (
            meta[0, 0] == 0 and meta[0, 1] == 1
        )  # zero-prior localized misses retained
        with pytest.raises(ValueError, match="all anchors"):
            batch_rows(item, False, i, 9)


def test_cached_input_identity_and_integrity(tmp_path):
    src = tmp_path / "image.jpg"
    src.write_bytes(b"first")
    original = [(src, [], "training")]
    key = key_for(src, [], "training", "train", False)
    folder = tmp_path / "train"
    folder.mkdir()
    p = folder / (key + "-0.npz")
    p.write_bytes(b"features")
    entry = {
        "file": p.name,
        "image": src.name,
        "group": "training",
        "view": 0,
        "sha256": digest(p),
    }
    idx = folder / "index.json"
    idx.write_text(json.dumps([entry]))
    assert check_index(tmp_path, idx, original, "train", None, False)["views"] == 1
    assert len(list(entries(tmp_path, "train"))) == 1
    for modified in (
        {"group": "test"},
        {"image": "other.jpg"},
        {"view": 1},
        {"file": "../held.npz"},
    ):
        idx.write_text(json.dumps([entry | modified]))
        with pytest.raises(ValueError, match="unauthorized"):
            check_index(tmp_path, idx, original, "train", None, False)
    idx.write_text(json.dumps([entry]))
    p.write_bytes(b"modified")
    with pytest.raises(ValueError, match="Damaged"):
        list(entries(tmp_path, "train"))
    src.write_bytes(b"other")
    with pytest.raises(ValueError, match="unauthorized"):
        check_index(tmp_path, idx, original, "train", None, False)


def test_train_augmentation_clipping_and_mirror():
    frame = np.random.default_rng(0).integers(0, 255, (40, 62, 3), dtype=np.uint8)
    truth = [[3.0, 3.0, 27.0, 32.0]]
    views = list(augment_mount(frame, truth, 2))
    assert len(views) == 12
    assert views[1][1] == [[35.0, 3.0, 59.0, 32.0]]
    for (im, gt), (im2, gt2) in zip(views, augment_mount(frame, truth, 2), strict=True):
        assert np.array_equal(im, im2) and gt == gt2
        assert all(0 <= a < x <= 62 and 0 <= b < y <= 40 for a, b, x, y in gt)


def head(rng, taps=(0, 1, 2, 3, 4)):
    result = {
        "prior": np.array([0.2, 0.3, 0.4], np.float32),
        "taps": np.array(taps, np.int64),
    }
    for level in range(3):
        n = int(selected(level, taps).sum())
        for key, shape in zip("wbvc", [(5, n), (5,), (1, 5), (1,)], strict=True):
            result[f"p{level}_{key}"] = rng.normal(0, 0.03, shape).astype(np.float32)
    return result


def test_mixing_keeps_one_projection_per_scale():
    rng = np.random.default_rng(1086)
    a, b = head(rng, (2, 4)), head(rng, (0, 1, 2))
    bias = [-0.4, 0.15, 0.1]
    w = combine([a, b], [[0, 0.25, 1], [1, 0.75, 0]], bias)
    assert [len(w[f"p{i}_w"]) for i in range(3)] == [5, 10, 5]
    x = [rng.normal(0, 0.1, (5, sum(widths(i)))).astype(np.float32) for i in range(3)]
    gain = np.repeat([0, 0.25, 1.0], 5)
    expected = (
        corrections(a, x) * gain + corrections(b, x) * (1 - gain) + np.repeat(bias, 5)
    )
    np.testing.assert_allclose(corrections(w, x), expected, atol=2e-7)
    with pytest.raises(ValueError):
        combine([a, b], [0.8, 0.8], bias)
    for change in (
        {"taps": np.array([4, 2])},
        {"extra": 0},
        {"prior": np.ones(2, np.float32)},
        {"p0_w": np.full_like(a["p0_w"], np.nan)},
    ):
        with pytest.raises(ValueError):
            validate(a | change)


def test_single_shared_graph_matches_development_output():
    onnx = pytest.importorskip("onnx")
    ort = pytest.importorskip("onnxruntime")
    from scripts.robot_features import TAPS

    rng = np.random.default_rng(1086)
    h = onnx.helper
    init = []
    inputs = []
    nodes = []
    x = []
    feed = {}

    def add(name, arr):
        inputs.append(h.make_tensor_value_info(name, onnx.TensorProto.FLOAT, arr.shape))
        feed[name] = arr

    # Use five independent taps per stride, plus the original output rows.
    # The fixture's auxiliary convolutions are only used to identify their inputs.
    for i, n in enumerate(LEVELS):
        features = []
        for j, (tap, c) in enumerate(zip(TAPS, widths(i), strict=True)):
            name = f"feature_{i}_{j}"
            values = rng.normal(0, 0.2, (1, c, 64 >> i, 64 >> i)).astype(np.float32)
            add(name, values)
            features.append(values.reshape(c, n).T)
            out = 2 if j == 2 else 1
            key = "model.23." + tap.format(i)
            weight = rng.normal(0, 0.04, (out, c, 1, 1)).astype(np.float32)
            bias = rng.normal(0, 0.1, (out,)).astype(np.float32)
            init.extend(
                [
                    onnx.numpy_helper.from_array(weight, key + ".weight"),
                    onnx.numpy_helper.from_array(bias, key + ".bias"),
                ]
            )
            nodes.append(
                h.make_node(
                    "Conv",
                    [name, key + ".weight", key + ".bias"],
                    [name + "_u"],
                    kernel_shape=[1, 1],
                )
            )
        x.append(np.hstack(features))
    boxes = rng.random((1, 4, sum(LEVELS)), dtype=np.float32)
    scores = rng.random((1, 2, sum(LEVELS)), dtype=np.float32)
    scores[0, 0, :4] = [0.249, 0.25, 0.26, 0.8]
    add("boxes", boxes)
    add("scores", scores)
    nodes.append(
        h.make_node(
            "Concat",
            ["boxes", "scores"],
            ["output0"],
            axis=1,
            name="/model.23/Concat_3",
        )
    )
    output = h.make_tensor_value_info(
        "output0", onnx.TensorProto.FLOAT, [1, 6, sum(LEVELS)]
    )
    model = h.make_model(
        h.make_graph(nodes, "fixture", inputs, [output], init),
        opset_imports=[h.make_opsetid("", 17)],
        ir_version=9,
    )
    weights = head(rng)
    assert len(HEADS) == 3
    logits = original_logits(x, prior_weights(model)) * np.repeat(
        weights["prior"], LEVELS
    ) + corrections(weights, x)
    expected = guarded_output(np.concatenate((boxes, scores), axis=1)[0], logits)
    graph = apply_head(model, weights)
    onnx.checker.check_model(graph)
    session = ort.InferenceSession(
        graph.SerializeToString(), providers=["CPUExecutionProvider"]
    )
    result = session.run(None, feed)[0]
    np.testing.assert_array_equal(result[:, :5], expected[:, :5])
    np.testing.assert_allclose(result[:, 5], expected[:, 5], atol=2e-7)
    np.testing.assert_array_equal(result[0, 5, 1:4], scores[0, 1, 1:4])


def test_excluded_group_cannot_change_training_or_normalization():
    torch = pytest.importorskip("torch")
    rng = np.random.default_rng(2)

    def samples():
        return [
            (
                rng.normal(0, 0.1, (44, sum(widths(i)))).astype(np.float16),
                np.tile(np.array([0.06, 0.48, 0.62, 1.2], np.float32), (44, 1)),
            )
            for i in range(3)
        ]

    groups = {"replay": samples(), "training": samples(), "unseen": samples()}
    recipe = replace(Recipe(), batch=16, updates=10, width=4)
    with torch.random.fork_rng(devices=[]):
        a = fit(groups, recipe, exclude=("unseen",))
        del groups["unseen"]
        b = fit(groups, recipe)
    assert all(np.array_equal(b[k], v) for k, v in a.items())


def test_pairs_expose_losses_even_if_totals_are_unchanged():
    def hit(cls, x):
        return {"label": cls, "bbox_xyxy": [x, 4, x + 8, 12], "confidence": 0.7}

    a, b, f = hit("robot", 0), hit("robot", 18), hit("fuel", 30)
    row = {
        "size": [80, 40],
        "known": ["robot", "fuel"],
        "truth": [a, b, f],
        "v2": [a, f],
        "v3": [a, f],
        "v4": [a, f],
        "v5": [b, f],
    }
    result = paired([row], "robot")
    assert result["v5_vs"]["v3"]["recovered"] == result["v5_vs"]["v3"]["lost"] == 1
    assert result["models"]["v5"]["precision"] == 1
    assert result["models"]["v5"]["recall"] == 0.5
    assert paired([dict(row, known=["fuel"])], "robot") is None
    assert same_fuel(row)
    assert not same_fuel(dict(row, v5=[b]))


def test_robot_sweep_keeps_ties_and_uses_real_cutoffs():
    from scripts.robot_curve import curve

    result = curve({0.91: (1, 0), 0.75: (1, 1), 0.25: (1, 0), 0.1: (0, 1)}, 4)
    assert len(result["points"]) == 4
    assert result["at_75pct_precision"]["cutoff"] == 0.25
    assert result["at_75pct_precision"]["matched"] == 3
    assert result["at_0_25"]["extra"] == 1
    assert result["area_from_0_01"] == pytest.approx(0.25 + 0.75 * 0.5)
    assert curve({0.9: (2, 1)}, 2)["at_75pct_precision"] is None
    assert curve({}, 2)["at_0_25"] is None
    with pytest.raises(ValueError):
        curve({}, 0)
    with pytest.raises(ValueError):
        curve({0.91: (3, 0)}, 2)


def test_confidence_matching_is_stable_and_one_to_one():
    from scripts.compare_joint import assignments, unmatched

    truth = [[0, 0, 8, 8], [15, 15, 30, 30]]
    hits = [
        {"confidence": level, "bbox_xyxy": box}
        for level, box in [(0.5, truth[0]), (0.7, truth[0]), (0.2, truth[1])]
    ]
    assert [i for _, i in assignments(truth, hits)] == [0, None, 1]
    assert unmatched(truth, hits[:2]) == {1}
    assert [i for _, i in assignments([], hits)] == [None, None, None]


def test_player_preserves_every_slider_threshold_and_envelope():
    from scripts.mounted_review import display_points
    from scripts.robot_curve import curve

    scores = {i / 1000: (int(i % 17 == 0), 1) for i in range(10, 1001)}
    raw = curve(scores, 80)["points"]
    shown = display_points(raw)
    assert len(shown) < len(raw) // 4

    def at(points, limit):
        return next((p for p in reversed(points) if p["cutoff"] >= limit), None)

    for i in range(1, 100):
        assert at(shown, i / 100) == at(raw, i / 100)

    # False positives trace a vertical line at one recall value. Its top is
    # the precision envelope, including when many scores share the same bin.
    def corners(points):
        return {p["recall"]: p["envelope"] for p in reversed(points) if p["matched"]}

    assert corners(shown) == corners(raw)


def test_late_drives_never_change_prior_panels():
    from scripts.mounted_report import ORIGINAL, PANELS, replay_panels
    from scripts.robot_sources import AUDIT, FRESH

    assert replay_panels(ORIGINAL + FRESH) == PANELS
    panels = replay_panels(ORIGINAL + FRESH + AUDIT)
    assert panels["combined"] == ORIGINAL + FRESH
    assert panels["five_matches"] == FRESH + AUDIT
    assert panels["all_onboard"] == ORIGINAL + FRESH + AUDIT
    assert set(panels["audit"]).isdisjoint(panels["combined"])
    with pytest.raises(ValueError, match="Missing supplemental"):
        replay_panels(ORIGINAL + FRESH + AUDIT[1:])


def test_no_audit_with_incomplete_lineage(tmp_path):
    from scripts.compare_mounted import compare
    from scripts.robot_sources import AUDIT, vehicle_splits

    with pytest.raises(ValueError, match="V5 comparison"):
        compare(None, None, tmp_path, tmp_path, audit=True)
    folder = tmp_path / AUDIT[0]
    folder.mkdir()
    (folder / "approved.json").write_text("[]")
    with pytest.raises(ValueError, match="manifest changed"):
        vehicle_splits(tmp_path, audit=True)


def test_calibration_is_global_and_precision_constrained():
    from scripts.calibrate_robot import choose

    def trial(shift, combined, added):
        def counts(x):
            return {"tp": x[0], "fp": x[1]}

        return {"shift": shift, "combined": counts(combined), "added": counts(added)}

    candidates = [
        trial(0, (102, 26), (21, 7)),  # pooled precision below 80%
        trial(-0.05, (100, 22), (20, 7)),  # extra set falls short
        trial(-0.10, (96, 24), (21, 7)),
        trial(-0.15, (96, 20), (20, 6)),
        trial(-0.20, (95, 16), (19, 4)),
    ]
    assert choose(candidates[::-1]) == -0.1
    with pytest.raises(ValueError, match="precision targets"):
        choose(candidates[:2])
    with pytest.raises(ValueError, match="precision targets"):
        choose([trial(0, (0, 0), (0, 0))])


def test_final_matches_are_disjoint_from_calibration_and_prior_checks():
    from scripts.mounted_report import ORIGINAL, replay_panels
    from scripts.robot_sources import AUDIT, CALIBRATION, CONFIRM_DRIVES, FRESH

    earlier = ORIGINAL + FRESH + AUDIT
    groups = replay_panels(earlier + CONFIRM_DRIVES)
    assert groups["entire"] == earlier + CONFIRM_DRIVES
    assert len(groups["nine_matches"]) == len(set(groups["nine_matches"])) == 9
    assert groups["confirmation"] == CONFIRM_DRIVES
    assert set(earlier).isdisjoint(groups["confirmation"])
    assert all(CALIBRATION not in rows for rows in groups.values())
    with pytest.raises(ValueError, match="Missing confirmation"):
        replay_panels(earlier + CONFIRM_DRIVES[:3])


def test_match_omission_uses_pooled_counts_instead_of_mean_frame_rates():
    from scripts.summarize_balanced import sensitivity

    def row(matches, extra, labels):
        return {"tp": matches, "fp": extra, "fn": labels - matches}

    def example(scale):
        return {
            "v2": row(1, 2, 5 * scale),
            "v3": row(3 * scale, scale, 5 * scale),
            "v4": row(4 * scale, 3 * scale, 5 * scale),
            "v5": row(3 * scale, scale, 5 * scale),
        }

    table = {"a": example(1), "b": example(2), "c": example(3)}
    table["c"]["v5"] = row(15, 3, 15)
    result = sensitivity(table)
    assert result["precision_vs_v3"]["passes"] == 3
    assert result["recall_vs_v4"]["passes"] == 2
    assert result["recall_vs_v4"]["min_points"] == pytest.approx(-20)
    assert result["recall_vs_v4"]["max_points"] == pytest.approx(10)
    table["a"]["v3"]["fn"] += 1
    with pytest.raises(ValueError, match="truth"):
        sensitivity(table)


def test_replication_requires_all_five_and_keeps_other_panels_intact():
    from scripts.mounted_report import ORIGINAL, replay_panels
    from scripts.robot_sources import (
        AUDIT,
        CALIBRATION,
        CONFIRM_DRIVES,
        EXPANSION,
        EXPANSION_DRIVES,
        FRESH,
        REPLICA_DRIVES,
        REPLICAS,
    )

    previous = ORIGINAL + FRESH + AUDIT + CONFIRM_DRIVES
    panels = replay_panels(previous + REPLICAS)
    assert all(panels[k] == v for k, v in replay_panels(previous).items())
    assert panels["replication"] == REPLICAS
    assert panels["post_calibration"] == CONFIRM_DRIVES + REPLICAS
    assert not set(panels["post_calibration"]).intersection(FRESH + AUDIT)
    assert len(set(panels["fourteen_matches"])) == 14
    assert panels["expanded"] == previous + REPLICAS
    assert {CALIBRATION, EXPANSION}.isdisjoint(panels["expanded"])
    assert set(REPLICA_DRIVES).isdisjoint(EXPANSION_DRIVES)
    for missing in (previous + REPLICAS[:-1], ORIGINAL + REPLICAS):
        with pytest.raises(ValueError, match="replication"):
            replay_panels(missing)


def test_motion_split_and_calibration_filter(tmp_path, monkeypatch):
    from scripts import calibrate_robot as cal
    from scripts.robot_sources import CALIBRATION, CONFIRM, EXPANSION, REPLICATION

    def row(name, i, group):
        return tmp_path / name / "images" / f"{i}.jpg", [], group

    old = [row("mounted-fit-v5", 1, "team190-2025-train")]
    add = [row(EXPANSION, i, "team190-2025-train") for i in range(137)]
    test = [row(k, i, k) for i, k in enumerate((CALIBRATION, CONFIRM, REPLICATION))]
    data, extra = cal.split_motion({"fit": old + add, "test": test})
    assert data == {"fit": old, "test": test} and extra == add
    with pytest.raises(ValueError, match="ungrouped"):
        cal.split_motion({"fit": old + add[:-1] + [row(EXPANSION, 137, "other")]})
    calls = []

    def fake(frame):
        calls.append(frame)
        return [0], None, None

    monkeypatch.setattr(cal, "unpack", lambda p, rows: (p, []))
    assert [r[0] for r in cal.additional(fake, test)] == [CALIBRATION]
    assert calls == [test[0][0]]


def test_blur_training_is_horizontal_and_preserves_truth():
    from scripts.robot_features import augment_blur

    im = np.zeros((9, 11, 3), np.uint8)
    im[4, 5] = 255
    truth = [[3, 1, 7, 8]]
    views = list(augment_blur(im, truth, 77))
    assert len(views) == 3
    for (image, labels), k in zip(views, (3, 5, 7), strict=True):
        assert labels == truth and image.shape == im.shape
        assert np.count_nonzero(image[4, :, 0]) == k
        assert np.count_nonzero(image[:, :, 0]) == k
    assert im[4, 5, 0] == 255


def test_motion_refit_only_replaces_middle_scale_and_excludes_the_held_camera(
    monkeypatch, tmp_path
):
    from scripts import calibrate_robot as cal

    seen = []

    def fake_fit(groups, level, recipe, exclude):
        seen.append((groups["a"][1][0].tolist(), level, exclude))
        return {"p1_c": np.array([0.75], np.float32)}

    def fake_data(*args, **kwargs):
        return {"a": [(np.array([2]),)] * 3}

    monkeypatch.setattr(cal, "fit_level", fake_fit)
    monkeypatch.setattr(cal, "data", fake_data)
    monkeypatch.setattr(cal, "extractor", lambda base: None)
    monkeypatch.setattr(cal, "cache_views", lambda *args, **kwargs: None)
    monkeypatch.setattr(cal, "check_index", lambda *args: {"views": 3})
    groups = {"a": [(np.array([1]),)] * 3}
    refine, selector = cal.motion_training(tmp_path, None, None, groups, [], [])
    weights = {
        "prior": np.array([0.3, 0.3, 0.3], np.float32),
        "p0_c": 1,
        "p1_c": 2,
        "p2_c": 3,
    }
    updated = refine(weights, "a")
    assert selector["stride"] == 16 and seen == [([1, 2], 1, ("a",))]
    np.testing.assert_allclose(updated["prior"], [0.3, 0.25, 0.3])
    np.testing.assert_allclose(weights["prior"], [0.3, 0.3, 0.3])
    assert (updated["p0_c"], updated["p2_c"]) == (1, 3)
    assert updated["p1_c"][0] == pytest.approx(-0.15)
    assert groups["a"][1][0].tolist() == [1]


def test_calibration_comparison_must_use_same_examples_and_baselines():
    from scripts.robot_sources import CALIBRATION
    from scripts.summarize_balanced import check_rows

    r = {
        "group": "test",
        "sha256": "x",
        "truth": [],
        "size": [1, 1],
        "known": ["robot"],
        "v2": [],
        "v3": [],
        "v4": [],
        "v5": [],
        "same_raw": True,
        "same_fuel": True,
    }
    check_rows([r], [r | {"v5": [1]}])
    for change in (
        {"sha256": "other"},
        {"v4": [1]},
        {"known": []},
        {"truth": [1]},
        {"same_fuel": False},
    ):
        with pytest.raises(ValueError):
            check_rows([r], [r | change])
    with pytest.raises(ValueError, match="Calibration"):
        check_rows([r | {"group": CALIBRATION}], [r | {"group": CALIBRATION}])


def test_app_replay_checks_each_cluster_and_keeps_order_irrelevant():
    from scripts.check_joint_runtime import agrees

    a = {
        "label": "fuel",
        "confidence": 0.87,
        "ball_count": 53,
        "bbox_xyxy": [0, 2, 160, 150],
    }
    b = {"label": "robot", "confidence": 0.99, "bbox_xyxy": [39, 20, 80, 68]}
    assert agrees([a, b], [b, a | {"confidence": 0.87001}])
    for changed in (
        {"label": "robot"},
        {"confidence": 0.85},
        {"ball_count": 52},
        {"bbox_xyxy": [0.2, 2, 160, 150]},
    ):
        assert not agrees([a, b], [a | changed, b])
    assert not agrees([a, a], [a, b])
    assert not agrees([a, b], [b])


def test_runtime_check_uses_pinned_model_and_class_order(tmp_path):
    from scripts.check_joint_runtime import config_for

    p = tmp_path / "last.onnx"
    p.write_bytes(b"fixture")
    engine = p.with_suffix(".engine")
    engine.write_bytes(b"compiled")
    meta = {
        "labels": ["fuel", "robot"],
        "branch": "one_to_many_full",
        "output_format": "yolov8_raw",
        "task": "detect",
        "input_size": [512, 512],
        "onnx_sha256": digest(p),
    }
    sidecar = p.with_suffix(".json")
    sidecar.write_text(json.dumps(meta))
    settings = config_for(p, digest(p), True)
    assert settings["group_fuel"] and not settings["refine_small_fuel"]
    assert (
        settings["backend"] == "opencv_onnx"
        and settings["confidence_threshold"] == 0.25
    )
    with pytest.raises(ValueError, match="engine hash"):
        config_for(engine, digest(p), True)
    sidecar.write_text(json.dumps(meta | {"engine_sha256": digest(engine)}))
    assert config_for(engine, digest(p), False)["backend"] == "tensorrt"
    engine.write_bytes(b"changed")
    with pytest.raises(ValueError, match="identities"):
        config_for(engine, digest(p), True)
    sidecar.write_text(json.dumps(meta | {"labels": ["robot", "fuel"]}))
    with pytest.raises(ValueError, match="identities"):
        config_for(p, digest(p), True)


def test_grouped_app_replay_records_differences_and_always_closes(
    tmp_path, monkeypatch
):
    import cv2

    from scripts import check_joint_runtime as runtime

    folder = tmp_path / "replay"
    folder.mkdir()
    im = folder / "test.png"
    assert cv2.imwrite(str(im), np.zeros((100, 120, 3), np.uint8))
    one = {"label": "fuel", "confidence": 0.7, "bbox_xyxy": [5, 5, 15, 15]}
    two = one | {"bbox_xyxy": [15, 5, 25, 15]}
    frame = {
        "same_raw": True,
        "same_fuel": True,
        "file": im.name,
        "sha256": digest(im),
        "size": [120, 100],
        "v5": [one, two],
    }
    (folder / "frames.json").write_text(json.dumps([frame]))
    (folder / "scores.json").write_text(
        json.dumps(
            {"frames": 1, "sha256": {"v5": "test"}, "confidence": 0.25, "nms": 0.45}
        )
    )
    events = []

    class Pipeline:
        def __init__(self, cfg):
            self.group = cfg["group_fuel"]

        def process(self, image):
            events.append("process")
            return runtime.group_fuel([one, two], 120, 100) if self.group else [one]

        def close(self):
            events.append("close")

    monkeypatch.setattr(runtime, "ObjectPipeline", Pipeline)
    monkeypatch.setattr(
        runtime, "config_for", lambda p, h, g: {"group_fuel": g, "backend": "test"}
    )
    assert runtime.check(folder, im, group=True)["matched_frames"] == 1
    assert runtime.check(folder, im)["different_frames"] == [
        {"index": 0, "classes": ["fuel"]}
    ]
    im.write_bytes(b"stale")
    with pytest.raises(ValueError, match="Changed input"):
        runtime.check(folder, im, group=True)
    assert events == ["process", "close", "process", "close", "close"]


def test_summary_rejects_partial_stale_or_mismatched_app_checks(tmp_path):
    from scripts.summarize_balanced import runtime_parity

    def summary():
        return runtime_parity(tmp_path, 3, "model", "rows")

    base = {
        "backend": "opencv_onnx",
        "model_sha256": "model",
        "reference_sha256": "rows",
        "frames": 3,
        "matched_frames": 3,
        "different_frames": [],
        "max_allowed_box_error_px": 0.1,
        "max_allowed_score_error": 0.001,
        "totals": {
            "robot_app_boxes": 3,
            "robot_reference_boxes": 3,
            "fuel_app_boxes": 5,
            "fuel_reference_boxes": 5,
        },
    }
    assert summary() == {}
    (tmp_path / "runtime-opencv_onnx.json").write_text(
        json.dumps(base | {"group_fuel": False})
    )
    with pytest.raises(ValueError, match="paired"):
        summary()
    path = tmp_path / "runtime-opencv_onnx-grouped.json"
    valid = base | {"group_fuel": True}
    path.write_text(json.dumps(valid))
    assert summary()["grouped"]["matched_frames"] == 3
    for override in (
        {"model_sha256": "other"},
        {"reference_sha256": "changed"},
        {"group_fuel": False},
        {"different_frames": [{"index": 1}]},
        {"max_allowed_box_error_px": 1},
        {"totals": base["totals"] | {"fuel_app_boxes": 7}},
    ):
        path.write_text(json.dumps(valid | override))
        with pytest.raises(ValueError, match="stale"):
            summary()
