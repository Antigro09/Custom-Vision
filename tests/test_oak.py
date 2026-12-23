"""OAK S2 contract checks. These use generated messages, never a physical camera."""
import copy
from datetime import timedelta
import json
from pathlib import Path
import time
from types import SimpleNamespace as NS
from unittest.mock import MagicMock

import cv2
import numpy as np
import pytest
import yaml

from custom_vision import app, oak, oak_depth
from custom_vision.config import validate_config
from custom_vision.java_stream import encode, HEADER, OBJECT, METRIC
from custom_vision.object_geometry import ObjectGeometry
from custom_vision.pickup import BLOCKED, CLEAR, UNKNOWN, DepthWatch, compact_frame
from custom_vision.practice import binding
from custom_vision.revisions import geometry_revisions

PROFILE = Path(__file__).parents[1] / "config/v8-oak-d-s2.yaml"
# Test fixtures only. These are not camera measurements.
K = [[800., 0., 640.], [0., 800., 360.], [0., 0., 1.]]
CAL = dict(width=1280, height=720, camera_matrix=K, dist_coeffs=[0.]*5,
           device_sha256="1"*64, source=oak.CALIBRATION_SOURCE)


def profile(tmp_path, metric=False):
    cfg = yaml.safe_load(PROFILE.read_text())
    cfg["networktables"]["enabled"] = cfg["dashboard"]["enabled"] = False
    p = cfg["pipelines"][0]
    if metric:
        (tmp_path / "test.json").write_text(json.dumps(CAL))
        p["calibration"] = "test.json"
        (tmp_path / "mock.engine").write_bytes(b"fixture")
        p["settings"]["model_path"] = "mock.engine"
        p["robot_to_camera"] = dict(translation_m=[.15,.05,.275], rotation_rpy_deg=[0.,0.,0.])
        p["geometry"] = dict(anchor="bbox_center", target_height_m=.075, max_range_m=5.)
        p["pickup"] = dict(mode="metric", depth_backend="depthai", label="fuel",
                           minimum_coverage=.35, stop_x_m=1.1, half_width_m=.6, obstacle_height_m=.21)
        p["camera"]["oak"].update(surface_offset_m=0., height_tolerance_m=.065,
                                  depth_floor_std_m=.012, depth_std_per_m2=.006)
    return cfg


def validated(tmp_path, metric=False):
    return validate_config(profile(tmp_path, metric), tmp_path)


def pair(value=2000, stamp=2., age=20.):
    return oak.OakFrame(stamp, age, 4., 8, np.full((720,1280), value, np.uint16), np.array(K))


def detection():
    return dict(label="fuel", class_id=0, bbox_xyxy=[540.,420.,580.,460.], confidence=.97)


def test_profile_preserves_v8_and_cannot_fall_back_to_uvc(tmp_path, monkeypatch):
    cfg = validated(tmp_path)
    p = cfg["pipelines"][0]
    assert p["settings"]["labels"] == ["fuel", "robot"] and p["settings"]["cuda_preprocess"]
    assert p["settings"]["temporal_robots"] and p["settings"]["group_fuel"]
    assert not binding(p, geometry_revisions(p, cfg))
    assert "pickup" not in p and not p["camera"]["capture_correction_verified"]
    monkeypatch.setattr(app, "_open_one", lambda *_: pytest.fail("opened webcam"))
    monkeypatch.setattr(oak, "OakCapture", lambda params: params["source"])
    assert app.open_camera(p["camera"]) == oak.SOURCE


@pytest.mark.parametrize("change", [dict(source=0), dict(backend="v4l2"), dict(stereo={}),
    dict(fourcc="MJPG"), dict(fps=60), dict(width=640), dict(controls=dict(focus=8)),
    dict(capture_correction_verified=True), dict(capture_latency_offset_ms=7)])
def test_no_webcam_or_calibration_inheritance(tmp_path, change):
    cfg = profile(tmp_path)
    cfg["pipelines"][0]["camera"].update(change)
    with pytest.raises(ValueError):
        validate_config(cfg, tmp_path)


@pytest.mark.parametrize("change", [dict(max_skew_ms=16), dict(auto_exposure="no"), dict(iso=5),
    dict(exposure_us=50000), dict(min_depth_m=0), dict(max_depth_m=.26), dict(binding={})])
def test_config_fails_closed(tmp_path, change):
    cfg = profile(tmp_path)
    cfg["pipelines"][0]["camera"]["oak"].update(change)
    with pytest.raises(ValueError):
        validate_config(cfg, tmp_path)


def test_metric_requires_measured_inputs(tmp_path):
    cfg = profile(tmp_path, True)
    for change in (dict(robot_to_camera=None), dict(calibration=None),
                   dict(geometry={"anchor": "bbox_bottom", "target_height_m": .07})):
        sample = copy.deepcopy(cfg)
        sample["pipelines"][0].update(change)
        with pytest.raises(ValueError):
            validate_config(sample, tmp_path)
    for change in (dict(depth_backend="sgbm"), dict(visual_odometry=True), dict(depth_backend="vpi_cuda")):
        sample = copy.deepcopy(cfg)
        sample["pipelines"][0]["pickup"].update(change)
        with pytest.raises(ValueError):
            validate_config(sample, tmp_path)
    for change in (dict(device_sha256=""), dict(source="brio"), dict(dist_coeffs=[.1]*5)):
        (tmp_path / "test.json").write_text(json.dumps(dict(CAL, **change)))
        with pytest.raises(ValueError):
            validate_config(cfg, tmp_path)
    more = profile(tmp_path)
    more["pipelines"].append(dict(more["pipelines"][0], name="two"))
    with pytest.raises(ValueError, match="single pipeline owner"):
        validate_config(more, tmp_path)


def sdk():
    dai = MagicMock()
    dai.Clock.now.return_value = timedelta(seconds=10)
    dai.CameraBoardSocket = NS(CAM_A="A",CAM_B="B",CAM_C="C")
    dai.ImgFrame.Type = NS(NV12="NV12", RAW16="RAW16")
    dai.UsbSpeed = NS(SUPER="Super", SUPER_PLUS="Super+")
    dai.Platform.RVC2 = "rvc2"
    return dai


def messages(skew=4., age=20., seq=4):
    def message(ms, depth):
        m = MagicMock()
        m.getType.return_value = "RAW16" if depth else "NV12"
        m.getTimestamp.return_value = timedelta(milliseconds=10000-ms)
        m.getSequenceNum.return_value = seq
        transform = m.getTransformation.return_value
        transform.isValid.return_value = transform.isAlignedTo.return_value = True
        transform.getSize.return_value = oak.MODE
        transform.getIntrinsicMatrix.return_value = K
        if depth:
            m.getFrame.return_value = pair().depth_mm
        else:
            m.getCvFrame.return_value = np.zeros((720,1280,3), np.uint8)
        return m
    return {"rgb":message(age-skew,False),"depth":message(age,True)}


def test_graph_device_links_and_manual_rgb_exposure(tmp_path):
    camera = validated(tmp_path)["pipelines"][0]["camera"]
    dai, graph = sdk(), MagicMock()
    rgb, left, right, stereo, sync = [MagicMock() for _ in range(5)]
    nodes = [rgb,left,right]
    for node in nodes:
        node.build.return_value = node
    graph.create.side_effect = [*nodes,stereo,sync]
    camera["oak"]["auto_exposure"] = False
    queue = oak.build_graph(dai, graph, camera)
    rgb.initialControl.setManualExposure.assert_called_once_with(5000,400)
    rgb.requestOutput.assert_called_once_with(size=(1280,720), type="NV12", fps=30, enableUndistortion=True)
    for node, socket, port in [(left, "B",stereo.left),(right,"C",stereo.right)]:
        node.build.assert_called_once_with(socket)
        node.requestOutput.return_value.link.assert_called_once_with(port)
    rgb.requestOutput.return_value.link.assert_any_call(stereo.inputAlignTo)
    stereo.initialConfig.setDepthUnit.assert_called_once_with(dai.LengthUnit.MILLIMETER)
    stereo.depth.link.assert_called_once_with(sync.inputs["depth"])
    stereo.disparity.link.assert_not_called()
    sync.setSyncAttempts.assert_called_once_with(-1)
    sync.setSyncThreshold.assert_called_once_with(timedelta(milliseconds=8))
    sync.setRunOnHost.assert_called_once_with(False)
    sync.out.createOutputQueue.assert_called_once_with(maxSize=1, blocking=False)
    assert queue is sync.out.createOutputQueue.return_value


def test_usb_and_fixed_focus_identity():
    dai, device = sdk(), MagicMock()
    device.getDeviceId.return_value = "fixture"
    device.getUsbSpeed.return_value = "Super"
    device.getDeviceName.return_value = "OAK-D-S2"
    device.getProductName.return_value = "OAK-D-S2-FF"
    device.getPlatform.return_value = "rvc2"
    features = [NS(socket=s, sensorName=name, hasAutofocus=False) for s,name in
                zip("ABC",["IMX378","OV9282","OV9282"])]
    device.getConnectedCameraFeatures.return_value = features
    digest = oak._check_device(dai, device, None)
    assert oak._check_device(dai, device, {"device_sha256":digest}) == digest
    with pytest.raises(RuntimeError, match="commissioned"):
        oak._check_device(dai, device, {"device_sha256":"0"*64})
    features[0].hasAutofocus = True
    with pytest.raises(RuntimeError, match="fixed-focus"):
        oak._check_device(dai, device, None)
    device.getUsbSpeed.return_value = "High"
    with pytest.raises(RuntimeError, match="USB 3"):
        oak._check_device(dai, device, None)


def test_no_camera_or_two_cameras_never_open_random_device(tmp_path):
    dai = sdk()
    for devices in ([],[1,2]):
        dai.Device.getAllAvailableDevices.return_value = devices
        with pytest.raises(RuntimeError, match="OAK"):
            oak.OakCapture(validated(tmp_path)["pipelines"][0]["camera"],dai)
        dai.Device.assert_not_called()


def test_message_timing_and_shape_validation():
    dai = sdk()
    settings = {"max_skew_ms":8}
    image, frame, previous = oak.unpack(dai, messages(), settings, None, lambda:99.)
    assert frame.matches(99., image.shape) and frame.age_ms == 20 and frame.skew_ms == 4
    for group in (messages(skew=9), messages(age=101), messages(age=1), messages(), messages(age=21,seq=5)):
        with pytest.raises(ValueError):
            oak.unpack(dai, group, settings, previous)
    for change in ("unaligned","wrong_type","wrong_size","bad_K","wrong_K"):
        group = messages()
        if change == "unaligned":
            group["depth"].getTransformation.return_value.isAlignedTo.return_value = False
        elif change == "wrong_type":
            group["depth"].getFrame.return_value = np.zeros((720,1280), np.uint8)
        elif change == "wrong_size":
            group["depth"].getFrame.return_value = np.zeros((400,640), np.uint16)
        elif change == "bad_K":
            group["rgb"].getTransformation.return_value.getIntrinsicMatrix.return_value = np.eye(2)
        else:
            settings["binding"] = {"camera_matrix": np.eye(3)}
        with pytest.raises(ValueError):
            oak.unpack(dai, group, settings, None)


def test_camera_surface_measurements_do_not_become_targets(tmp_path):
    options = validated(tmp_path)["pipelines"][0]["camera"]["oak"]
    d = detection()
    ds = [d,dict(d,ball_count=3),dict(d,label="robot",class_id=1),
          dict(d,label="robot",temporal_recovery=True)]
    stats = oak_depth.annotate_depth(ds, pair(), options)
    assert stats["measured"] == 2
    np.testing.assert_allclose(d["oak_depth"]["surface_xyz_m"],[-.2,.2,2.])
    assert "robot_relative" not in d and "oak_depth" not in ds[1] and "oak_depth" not in ds[3]
    assert "oak_depth" in ds[2]
    for holes in (0,65535,180):
        oak_depth.annotate_depth(ds, pair(holes), options)
        assert not any("oak_depth" in v for v in ds)
    edge = pair()
    edge.depth_mm[:,560:] = 4000
    assert oak_depth.sample_depth(edge.depth_mm,d["bbox_xyxy"],options)[1] == "oak_mixed_depth"


def test_robot_projection_binding_and_stream_no_disparity(tmp_path):
    cfg = validated(tmp_path,True)
    p = cfg["pipelines"][0]
    rev = geometry_revisions(p,cfg)
    first = binding(p,rev)
    assert first
    changed = copy.deepcopy(p)
    changed["calibration_data"]["device_sha256"] = "0"*64
    assert rev != geometry_revisions(changed,cfg)
    geometry = ObjectGeometry(p["geometry"],p["calibration_data"],p["robot_to_camera"],joint_fuel=True)
    geometry.configure_oak(p["camera"])
    shape = (720,1280,3)
    d = detection()
    res = geometry.enrich([d,dict(d,class_id=1,label="robot")],shape,2.,pair=pair())
    t = res["objects"]["selected_target"]
    assert len(res["objects"]["targets"]) == 1 and t["method"] == oak.METHOD
    np.testing.assert_allclose(t["translation_m"],[2.15,.25,.075],atol=1e-5)
    assert t["optical_depth_m"] == 2 and "disparity_px" not in t
    packet = dict(res,type="object", pipeline=p["name"], boot_id="test", packet_seq=1, frame_id=7,
                  capture_monotonic_us=2000000, connected=True, frame_size=[1280,720], latency_ms=3.)
    raw = encode(packet, first, 8)
    flag = OBJECT.unpack_from(raw,HEADER.size+1+len(p["name"]))[-1]
    assert flag & 32 and not flag & 4
    assert METRIC.unpack_from(raw, HEADER.size+1+len(p["name"])+OBJECT.size+5)[-1] == 0
    compact = compact_frame(packet, dict(p["pickup"],revision=first))
    assert t["translation_m"][0] in compact
    for i, observation in enumerate((None,pair(stamp=2.),pair(0,stamp=5.),pair(3500,stamp=6.)),3):
        assert not geometry.enrich([d], shape, i, pair=observation)["objects"]["valid"]


def test_obstacles_from_mm_no_host_matcher(tmp_path,monkeypatch):
    p = validated(tmp_path,True)["pipelines"][0]
    monkeypatch.setattr(cv2, "StereoSGBM_create", lambda **kw: pytest.fail("host matcher"))
    watch = DepthWatch(p)
    assert not hasattr(watch,"matcher")
    assert watch.observe(pair(0)) == (UNKNOWN,[])
    assert watch.observe(pair(120))[0] == BLOCKED
    assert watch.observe(pair(900))[0] == BLOCKED
    assert watch.observe(pair(3000))[0] == CLEAR
    assert watch.observe(pair(0)) == (UNKNOWN,[]) and watch.candidates == []


@pytest.mark.parametrize("kind", ["connected","unpaired","expired"])
def test_runtime_capture_is_atomic(tmp_path,monkeypatch,kind):
    cfg = validated(tmp_path)
    calls = []
    detector = NS(geometry=ObjectGeometry({},joint_fuel=True), process=lambda f: calls.append(f.shape) or [detection()])
    monkeypatch.setattr(app, "make_detector", lambda *_: detector)
    image = np.zeros((720,1280,3),np.uint8)
    cap = NS(read=lambda: (True,image),release=lambda:True)
    monkeypatch.setattr(app, "open_camera",lambda *_:cap)
    rt = app.Runtime(cfg,max_frames=1)
    result = []
    rt.publisher.publish = result.append
    cap.last_capture_monotonic = stamp = time.monotonic()
    cap.last_pair = None if kind == "unpaired" else pair(stamp=stamp,age=100. if kind == "expired" else 33.)
    rt.camera_worker(next(iter(rt.groups.values())))
    out = result[0]
    if kind != "connected":
        assert not out["connected"] and not calls and not out["detections"]
        return
    assert out["connected"] and out["oak"]["measured"] == 1 and out["capture_latency_offset_ms"] == 33.
    assert not out["objects"]["valid"] and "_pickup" not in out
    assert out["latency_ms"] >= 33 and not out["timing"]["capture_correction_verified"]


def test_coverage_counts_only_in_range_depth(tmp_path):
    settings = validated(tmp_path)["pipelines"][0]["camera"]["oak"]
    for value in [0, 20, 240, 6001, 65535]:
        frame = pair(value)
        frame.depth_mm[:, :640] = 1500
        assert oak_depth.annotate_depth([], frame, settings)["valid_fraction"] == .5
    for value in [250, 6000]:
        assert oak_depth.depth_coverage(pair(value).depth_mm, settings) == 1.


def test_oak_rejects_unrecognized_controls_and_unmeasured_timing(tmp_path):
    cfg = profile(tmp_path)
    cfg["pipelines"][0]["camera"]["oak"]["autofocus"] = True
    with pytest.raises(ValueError, match="Unknown"):
        validate_config(cfg, tmp_path)
    cfg = profile(tmp_path, True)
    cfg["pipelines"][0]["camera"]["capture_correction_verified"] = True
    with pytest.raises(ValueError, match="uncertainty"):
        validate_config(cfg, tmp_path)


def test_unplug_and_bad_group_do_not_reuse_last_depth(tmp_path, monkeypatch):
    dai, queue = sdk(), MagicMock()
    dai.Device.getAllAvailableDevices.return_value = ["fixture"]
    monkeypatch.setattr(oak, "_check_device", lambda *args: "1"*64)
    monkeypatch.setattr(oak, "build_graph", lambda *args: queue)
    cap = oak.OakCapture(validated(tmp_path)["pipelines"][0]["camera"], dai)
    queue.get.side_effect = [messages(), messages(), messages(age=102, seq=5), messages(age=18, seq=6),
                             None, RuntimeError("unplugged")]
    assert cap.read()[0] and cap.last_pair.sequence == 4
    assert cap.calibration()["device_sha256"] == "1"*64
    assert cap.read()[0] and cap.last_pair.sequence == 6
    assert cap.dropped_frames == 1
    for problem in ("timed out", "unplugged"):
        with pytest.raises(RuntimeError, match=problem):
            cap.read()
        assert cap.last_pair is None
        with pytest.raises(RuntimeError, match="Read"):
            cap.calibration()
    assert cap.release()
    dai.Pipeline.return_value.__exit__.assert_called_once()
    dai.Device.return_value.__exit__.assert_called_once()


@pytest.mark.parametrize("mode", ["good", "blank", "wrong_range", "changed", "existing"])
def test_check_oak_exports_only_live_intrinsics(tmp_path, monkeypatch, mode):
    from scripts import check_oak_s2
    from dataclasses import replace
    camera = validated(tmp_path)["pipelines"][0]["camera"]
    cap = MagicMock()
    monkeypatch.setattr(check_oak_s2, "OakCapture", lambda camera: cap)
    cap.calibration.return_value = CAL
    frame = pair(0 if mode == "blank" else 1500)
    if mode == "changed":
        frame.matrix[0, 0] += 1.
    ids = iter(range(20))
    def read():
        i = next(ids)
        cap.last_pair = replace(frame, captured_s=i/30., sequence=i+(i>15))
    cap.read.side_effect = read
    path = tmp_path / "calibration/oak-s2.json"
    if mode == "existing":
        path.parent.mkdir()
        path.write_text("preserve")
    if mode == "good":
        stats = check_oak_s2.check(camera, 10, 1.5, .05, path)
        assert stats["skipped_rgb_sequences"] == 1 and stats["fps"] == 30
        assert stats["center_samples"] == 10 and stats["abs_error_m"]["p95"] == 0
        assert json.loads(path.read_text()) == CAL
        assert stats["rgb_half_angles_deg"]["down"] == pytest.approx(24.17, abs=.02)
    else:
        with pytest.raises(ValueError):
            check_oak_s2.check(camera, 10, 1.8 if mode == "wrong_range" else 1.5, .05, path)
        if mode == "existing":
            assert path.read_text() == "preserve"
            cap.read.assert_not_called()
            return
        assert not path.exists()
    cap.release.assert_called_once()


def test_scaled_dashboard_shows_single_surface_z_but_not_group_z(monkeypatch):
    from custom_vision.overlay import _draw_objects
    labels = []
    monkeypatch.setattr(cv2, "putText", lambda image, text, *args: labels.append(text))
    hit = detection()
    hit["oak_depth"] = {"optical_depth_m": 1.25}
    _draw_objects(np.zeros((360, 640, 3), np.uint8), [hit, dict(detection(), ball_count=7)], {},
                  np.array([.5,.5]), True)
    assert labels == ["fuel Z 1.25m", "FUEL x 7"]
