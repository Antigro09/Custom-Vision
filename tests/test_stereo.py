"""Camera-free synchronization, calibration, correspondence and producer tests."""
from copy import deepcopy
import json
from pathlib import Path
import time
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from custom_vision import app
from custom_vision.config import load_config, validate_config
from custom_vision.home_layout import make_layout
from custom_vision.object_geometry import ObjectGeometry
from custom_vision.publisher import wire_packet
from custom_vision.revisions import geometry_revisions
from custom_vision.stereo import (DualCapture, Pair, Rectifier, split_pair,
                                  validate_stereo, validate_transport)
from custom_vision.stereo_setup import fit, grid

ROOT = Path(__file__).resolve().parents[1]
K = dict(width=320, height=240, camera_matrix=[[200., 0., 160.], [0., 200., 120.], [0., 0., 1.]],
         dist_coeffs=[0.]*5)
MOUNT = dict(translation_m=[0., 0., .2], rotation_rpy_deg=[0., 0., 0.])
STEREO = dict(format="rectified_sbs_left_first", rectification_verified=True, baseline_m=.1,
              disparity_std_px=.4, depth_floor_std_m=.005, surface_offset_m=0., min_depth_m=.25,
              max_depth_m=4., height_tolerance_m=.1)
CAMERA = dict(width=640, height=240, source=0, backend="v4l2", fps=60, stereo=STEREO)
PIPELINE = dict(camera=CAMERA, robot_to_camera=MOUNT, calibration_data=K, geometry={},
                name="front_objects", type="object", settings={"backend": "contour"})


def pair(disparity=20, time_s=1.):
    left = np.random.default_rng(1086).integers(0, 256, (240, 320, 3), dtype=np.uint8)
    right = np.roll(left, -disparity, axis=1)
    return Pair(left, right, time_s)


def detection(x=160, y=160, side=16):
    return dict(class_id=0, label="synthetic_piece", confidence=.91,
                bbox_xyxy=[x-side, y-side, x+side, y+side])


def geometry(settings=None, camera=CAMERA):
    result = ObjectGeometry(settings, K, MOUNT)
    result.configure_stereo(camera)
    return result


def process(p, settings=None, camera=CAMERA, **kw):
    return geometry(settings, camera).enrich([detection(**kw)], p.left.shape, p.captured_s, pair=p)


def packet():
    seed = json.loads((ROOT/"protocol/fixtures/objects_compact_covariance_selection.json").read_text())
    obs = process(pair(time_s=seed["capture_monotonic_us"]/1e6))
    seed.update(**obs, frame_size=[320, 240], **geometry_revisions(PIPELINE, {}))
    return wire_packet(seed)


def test_robust_geometry_wire_and_nonzero_uncertainty():
    p = pair()
    raw = np.concatenate((p.left, p.right), axis=1)
    eyes = split_pair(raw, 1., CAMERA)
    assert np.shares_memory(eyes.left, raw) and np.shares_memory(eyes.right, raw)
    assert Rectifier(K, CAMERA)(eyes) is eyes
    target = process(eyes, x=140)["objects"]["selected_target"]
    assert target["translation_m"] == pytest.approx([1., .1, 0.], abs=.003)
    assert target["optical_depth_m"] == pytest.approx(1., abs=.003)
    assert target["disparity_px"] == pytest.approx(20., abs=.04)
    assert target["depth_std_m"] == pytest.approx(.02062, abs=.0002)
    covariance = target["uncertainty"]["covariance_xy_m2"]
    assert np.linalg.eigvalsh(covariance).min() > 0
    assert target["method"] == "rectified_stereo_depth"
    assert target["approach"]["path_validated"] is False
    from test_protocol import VALIDATOR
    VALIDATOR.validate(packet())
    assert packet()["detections"][0]["robot_relative"] == {"valid": True, "track_id": 1}


def test_offset_along_optical_ray_uncertainty_and_height_gates():
    cam = dict(CAMERA, stereo=dict(STEREO, surface_offset_m=.08))
    result = process(pair(), camera=cam, x=140)["objects"]["selected_target"]
    delta = np.array(result["translation_m"]) - [1, .1, 0]
    assert np.linalg.norm(delta) == pytest.approx(.08, abs=.004)
    assert delta[2] < 0
    for settings, reason in [(dict(target_height_m=.4), "stereo_unexpected_height"),
                             (dict(max_position_std_m=.01), "position_uncertainty_too_large")]:
        rejected = process(pair(), settings)
        assert not rejected["objects"]["valid"]
        assert rejected["detections"][0]["robot_relative"]["invalid_reason"] == reason


@pytest.mark.parametrize("kind", ("reversed", "zero", "flat", "periodic", "occluded", "tiny", "clipped", "late", "wrong_shape"))
def test_no_fake_range_no_plane_fallback(kind):
    p = pair()
    if kind == "reversed":
        p = Pair(p.right, p.left, 1.)
    elif kind == "zero":
        p = pair(0)
    elif kind == "flat":
        p.left[:] = p.right[:] = 235
    elif kind == "periodic":
        p.left[:] = p.right[:] = (np.arange(320)[None, :, None] % 8)*31
    elif kind == "occluded":
        p.right[:] = 0
    elif kind == "wrong_shape":
        p = Pair(p.left, p.right[:-1], 1.)
    d = detection(side=3) if kind == "tiny" else detection(x=8) if kind == "clipped" else detection()
    rejected = geometry({"target_height_m": 0.}).enrich(
        [d], p.left.shape, 2. if kind == "late" else 1., pair=p)
    assert not rejected["objects"]["valid"]
    assert rejected["objects"]["selected_target"] is None
    assert rejected["detections"][0]["robot_relative"]["invalid_reason"]


class Stream:
    def __init__(self, stamps):
        self.stamps = iter(stamps)
        self.dropped_frames = 0
        self.closed = False

    def read(self, timeout):
        assert 0 <= timeout <= 1.
        stamp = next(self.stamps, None)
        if stamp is None:
            return False, None
        self.last_device_ms = stamp
        self.last_capture_monotonic = (stamp+5.) / 1000
        return True, stamp

    def release(self):
        self.closed = True


def test_dual_matches_device_stamps_and_drops_older_frame():
    a, b = Stream([1000., 1016., 1033.]), Stream([1017., 1034.])
    cap = DualCapture(a, b, 2.)
    assert cap.read() == (True, (1016., 1017.))
    assert cap.last_capture_monotonic == 1.021
    assert cap.last_skew_ms == 1.
    assert cap.read() == (True, (1033., 1034.))
    assert cap.dropped_frames == 1
    assert cap.read() == (False, None)
    assert cap.release() and a.closed and b.closed
    assert not DualCapture(Stream([1000., 1016.]), Stream([1009.]), 2.).read()[0]


@pytest.mark.parametrize("stamp", [0., -1., float("nan"), float("inf"), 999., 1000.])
def test_dual_rejects_unusable_stamps(stamp):
    cap = DualCapture(Stream([1000., stamp]), Stream([1000., 1017.]), 2.)
    assert cap.read()[0]
    with pytest.raises(ValueError, match="timestamp"):
        cap.read()


def test_dual_open_releases_on_failure_and_rejects_device_aliases(monkeypatch):
    stereo = dict(STEREO, format="rectified_dual_v4l2", right_source="/dev/video0", max_skew_ms=2.)
    camera = dict(CAMERA, width=320, stereo=stereo)
    with pytest.raises(ValueError, match="distinct"):
        validate_transport(camera)
    stereo["right_source"] = 2
    validate_stereo(stereo, K, camera, {})
    p = pair()
    assert split_pair((p.left, p.right), 1., camera).left is p.left
    with pytest.raises(ValueError):
        split_pair((p.left, p.right[:-1]), 1., camera)
    stream = Stream([])

    def open_stream(cfg, *, device_clock):
        assert device_clock
        if cfg["source"] == 2:
            raise RuntimeError("busy")
        return stream

    monkeypatch.setattr(app, "_open_one", open_stream)
    with pytest.raises(RuntimeError, match="busy"):
        app.open_camera(camera)
    assert stream.closed
    with pytest.raises(ValueError, match="half"):
        validate_transport(dict(camera, fps=120, stereo=dict(stereo, max_skew_ms=5.)))


def chessboards():
    obj = grid(9, 6, .035)
    rng = np.random.default_rng(92)
    images = []
    k = np.array([[510., 0., 400.], [0., 510., 300.], [0., 0., 1.]])
    for _ in range(25):
        angles = rng.uniform(-.35, .35, 3)
        t = rng.uniform([-.35, -.25, .88], [.12, .12, 1.4])
        images.append(tuple(cv2.projectPoints(obj, angles, t-shift, k, None)[0]
                            for shift in (np.zeros(3), np.array([.09, 0., 0.]))))
    return images


def test_calibrate_validate_maps_baseline_and_revision():
    boards = chessboards()
    model = fit((800, 600), boards, 9, 6, .035)
    assert model["stereo_baseline_m"] == pytest.approx(.09, abs=1e-5)
    assert model["stereo_validation"]["held_pairs"] == 5
    cam = dict(CAMERA, width=1600, height=600, stereo=dict(
        STEREO, format="sbs_left_first", baseline_m=model["stereo_baseline_m"]))
    validate_stereo(cam["stereo"], model, cam, {})
    eyes = split_pair(np.zeros((600, 1600, 3), np.uint8), 1., cam)
    result = Rectifier(model, cam)(eyes)
    assert result.left.shape == (600, 800, 3) and result.right.shape == result.left.shape
    cfg = dict(PIPELINE, camera=cam, calibration_data=model)
    rev = geometry_revisions(cfg, {})
    model["stereo_rectification"]["right"]["dist_coeffs"][0] += .01
    assert geometry_revisions(cfg, {})["calibration_revision"] != rev["calibration_revision"]
    with pytest.raises(ValueError, match="baseline"):
        validate_stereo(dict(cam["stereo"], baseline_m=.111), model, cam, {})
    with pytest.raises(ValueError, match="eye order"):
        fit((800, 600), [(b, a) for a, b in boards], 9, 6, .035)
    boards[0][1][:, :, 1] += 12
    with pytest.raises(ValueError, match="held-out"):
        fit((800, 600), boards, 9, 6, .035)


def test_roles_home_layout_and_missing_calibration():
    pi = load_config(ROOT/"config/orange-pi-tags.yaml")
    assert pi["device_role"] == "orange_pi_5_tags" and not pi["networktables"]["enabled"]
    with pytest.raises(ValueError, match="objects only"):
        validate_config(dict(pi, device_role="jetson_objects"), ROOT)
    with pytest.raises(ValueError, match="mount"):
        load_config(ROOT/"config/jetson-stereo.yaml")
    layout = make_layout(4, 3, [(101, 4, 2, .9, 180), (102, 4, 1, .9, 180)])
    assert len(layout["tags"]) == 2
    with pytest.raises(ValueError):
        make_layout(4, 3, [(101, 4, 2, .9, 180)] * 2)
    with pytest.raises(ValueError):
        make_layout(4, 3, [(1, 4, 2, .9, 180)])


def test_camera_worker_detects_only_left(monkeypatch):
    p = pair()
    seen = []
    published = []

    def detect(image):
        seen.append(image)
        return [detection()]

    detector = SimpleNamespace(geometry=geometry(), process=detect)
    monkeypatch.setattr(app, "make_detector", lambda *_: detector)
    cap = SimpleNamespace(read=lambda: (True, np.concatenate((p.left, p.right), axis=1)), release=lambda: True)
    monkeypatch.setattr(app, "open_camera", lambda *_: cap)
    runtime = app.Runtime(dict(pipelines=[deepcopy(PIPELINE)], max_frame_age_ms=500,
                               networktables=dict(enabled=False), dashboard=dict(enabled=False)), max_frames=1)
    runtime.publisher.publish = published.append
    cap.last_capture_monotonic = time.monotonic()
    runtime.camera_worker(next(iter(runtime.groups.values())))
    assert len(seen) == 1
    np.testing.assert_array_equal(seen[0], p.left)
    assert published[0]["objects"]["valid"] and published[0]["frame_size"] == [320, 240]


def test_many_textured_matches_have_no_row_count_limit():
    p = pair()
    anchors = [(x, y) for x in range(100, 260, 20) for y in range(30, 190, 20)]
    boxes = [detection(x, y)["bbox_xyxy"] for x, y in anchors]
    matches = list(geometry().stereo.estimates(p, anchors, boxes))
    assert len(matches) == 64
    for estimate, error in matches:
        assert error is None
        assert estimate[2] == pytest.approx(20, abs=.2)
