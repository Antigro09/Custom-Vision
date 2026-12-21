"""Real HTTP, preview scheduling/race tests, and representative UVC output."""
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import shutil
import subprocess
import threading
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import cv2
import numpy as np
import pytest

from custom_vision.dashboard import Dashboard
from custom_vision import device_controls as controls


def test_browser_request_and_status_regressions():
    node = shutil.which("node")
    if not node:
        pytest.skip("Node is unavailable for browser client regression tests")
    script = Path(__file__).with_name("dashboard_client.test.cjs")
    result = subprocess.run([node, "--test", str(script)], capture_output=True, text=True, timeout=15)
    assert result.returncode == 0, result.stdout + result.stderr


MODE_OUTPUT = """
ioctl: VIDIOC_ENUM_FMT
    Type: Video Capture
    [0]: 'MJPG' (Motion-JPEG, compressed)
        Size: Discrete 1280x800
            Interval: Discrete 0.008s (120.000 fps)
            Interval: Discrete 0.017s (60.000 fps)
        Size: Discrete 640x400
            Interval: Discrete 0.005s (200.000 fps)
    [1]: 'YUYV' (YUYV 4:2:2)
        Size: Discrete 640x480
            Interval: Discrete 0.033s (30.000 fps)
        Size: Stepwise 32x32 - 4096x4096 with step 2/2
            Interval: Discrete 0.033s (30.000 fps)
"""
CONTROL_OUTPUT = """
User Controls
                     brightness 0x00980900 (int)    : min=0 max=255 step=1 default=128 value=128
                           gain 0x00980913 (int)    : min=0 max=100 step=2 default=0 value=10
          white_balance_automatic 0x0098090c (bool)   : default=1 value=1
                  auto_exposure 0x009a0901 (menu)   : min=0 max=3 default=3 value=1
                                1: Manual Mode
                                3: Aperture Priority Mode
         exposure_time_absolute 0x009a0902 (int)    : min=1 max=10000 step=1 default=156 value=156 flags=inactive
                  camera_status 0x00980920 (int)    : min=0 max=255 step=1 default=0 value=1 flags=read-only
"""


class Controller:
    def __init__(self):
        self.calls = []

    def get_config(self):
        return {"pipelines": [{"name": "front_tags", "type": "apriltag"}], "dashboard": {"port": 5801}}

    def apply_config(self, data):
        if "pipelines" not in data:
            raise ValueError("At least one pipeline is required")
        self.calls.append(("config", data))
        return {"ok": True, "restart_required": False}

    def upload_calibration(self, pipeline, data):
        self.calls.append(("calibration", pipeline, data))
        return {"ok": True}

    def upload_field_layout(self, data):
        self.calls.append(("field", data))
        return {"ok": True}


@pytest.fixture
def dashboard():
    instance = Dashboard({"host": "127.0.0.1", "port": 0, "stream_fps": 10}, Controller())
    yield instance
    instance.close()


def base(dashboard):
    return f"http://127.0.0.1:{dashboard.server.server_port}"


def get(dashboard, path):
    with urlopen(base(dashboard) + path, timeout=3) as response:
        return response.read()


def post(dashboard, path, data, *, token=True, headers=None):
    initial = json.loads(get(dashboard, "/api/config"))
    fields = {"Content-Type": "application/json"}
    if token:
        fields["X-Custom-Vision-CSRF"] = initial["csrf_token"]
    fields.update(headers or {})
    request = Request(base(dashboard) + path, data=json.dumps(data).encode(), headers=fields, method="POST")
    with urlopen(request, timeout=3) as response:
        return json.load(response)


def payload(connected=True, **extra):
    return {"pipeline": "front_tags", "connected": connected, "detections": [], "frame_id": 42, **extra}


def test_uvc_modes_are_complete_tuples_not_cartesian_product():
    modes = controls.parse_modes(MODE_OUTPUT)
    assert len(modes) == 4
    assert modes[0] == {"fourcc": "MJPG", "width": 1280, "height": 800, "fps": 120}
    assert modes[-1] == {"fourcc": "YUYV", "width": 640, "height": 480, "fps": 30}
    assert not any(m["fourcc"] == "YUYV" and m["fps"] == 120 for m in modes)


def test_uvc_controls_only_allow_advertised_ranges_and_menus():
    specs = controls.parse_controls(CONTROL_OUTPUT)
    assert controls.validate_controls({"brightness": 37, "auto_exposure": 1, "white_balance_automatic": 0}, specs)
    for values in ({"focus": 12}, {"gain": 3}, {"brightness": 256}, {"brightness": True},
                   {"auto_exposure": 2}, {"exposure_time_absolute": 10}, {"camera_status": 0}):
        with pytest.raises(ValueError):
            controls.validate_controls(values, specs)
    exposure = next(c for c in specs if c["name"] == "auto_exposure")
    assert exposure["menu"] == {"1": "Manual Mode", "3": "Aperture Priority Mode"}


def test_uvc_invalid_control_batch_does_not_write(monkeypatch):
    calls = []
    def run(source, *args):
        calls.append((source, args))
        return CONTROL_OUTPUT
    monkeypatch.setattr(controls, "_run", run)
    with pytest.raises(ValueError):
        controls.apply_controls(0, {"brightness": 80, "focus": 10})
    assert calls == [("/dev/video0", ("--list-ctrls-menus",))]
    assert controls.apply_controls(0, {"brightness": 128, "auto_exposure": 1}) == {"auto_exposure": 1, "brightness": 128}
    assert calls[-2][1] == ("--set-ctrl", "auto_exposure=1,brightness=128")


def test_uvc_source_rejects_non_device_paths_and_shell_text():
    assert controls.device_path(1) == "/dev/video1"
    for source in (True, -1, "/etc/passwd", "0; touch /tmp/unwanted", "videotestsrc ! appsink"):
        with pytest.raises(ValueError):
            controls.device_path(source)


def test_dashboard_serves_self_contained_ui_and_no_arbitrary_files(dashboard):
    page = get(dashboard, "/")
    assert b"Live preview" in page and b"Robot &amp; field" in page
    assert b"collectSettings" in get(dashboard, "/static/app.js")
    assert b"--accent" in get(dashboard, "/static/style.css")
    for path in ("/static/../../PROJECT_MEMORY.md", "/frame/../anything", "/frame/%2Fetc%2Fpasswd"):
        with pytest.raises(HTTPError) as error:
            get(dashboard, path)
        assert error.value.code == 404


def test_dashboard_configuration_uploads_and_validation(dashboard):
    assert post(dashboard, "/api/config", {"pipelines": []})["ok"]
    assert post(dashboard, "/api/calibration", {"pipeline": "front_tags", "data": {"width": 1280}})["ok"]
    assert post(dashboard, "/api/field-layout", {"data": {"tags": []}})["ok"]
    assert len(dashboard.controller.calls) == 3
    for path, data in (("/api/config", {}), ("/api/calibration", {"pipeline": "../escape", "data": {}}),
                       ("/api/field-layout", {"data": []})):
        with pytest.raises(HTTPError) as error:
            post(dashboard, path, data)
        assert error.value.code == 400
    assert len(dashboard.controller.calls) == 3


def test_dashboard_blocks_cross_origin_and_missing_tokens(dashboard):
    for headers, token in (({}, False), ({"Origin": "https://unrelated.example"}, True),
                           ({"Sec-Fetch-Site": "cross-site"}, True), ({"Content-Type": "text/plain"}, True)):
        with pytest.raises(HTTPError) as error:
            post(dashboard, "/api/config", {"pipelines": []}, headers=headers, token=token)
        assert error.value.code in (403, 415)
    assert dashboard.controller.calls == []
    assert post(dashboard, "/api/config", {"pipelines": []}, headers={"Origin": base(dashboard)})["ok"]


def test_dashboard_rejects_oversized_body_before_controller(dashboard):
    with pytest.raises(HTTPError) as error:
        post(dashboard, "/api/config", {}, headers={"Content-Length": str(1024 * 1024 + 1)})
    assert error.value.code == 413
    assert dashboard.controller.calls == []


def test_dashboard_read_only_without_controller():
    dashboard = Dashboard({"host": "127.0.0.1", "port": 0})
    try:
        assert json.loads(get(dashboard, "/api/config"))["writable"] is False
        with pytest.raises(HTTPError) as error:
            post(dashboard, "/api/config", {})
        assert error.value.code == 405
    finally:
        dashboard.close()


def test_preview_is_demand_driven_and_rotation_does_not_mutate_input(dashboard):
    rendered = threading.Event()
    frame = np.zeros((50, 80, 3), np.uint8)
    def render(data, incoming):
        assert incoming is frame
        assert threading.current_thread() is dashboard.encoder_thread
        rendered.set()
        return incoming
    dashboard.set_renderer(render)
    dashboard.update(payload(preview_settings={"rotation_deg": 90}), frame)
    assert not rendered.wait(.05), "No viewer should mean no rendering work"
    jpeg = get(dashboard, "/frame/front_tags")
    assert rendered.is_set()
    decoded = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    assert decoded.shape == (80, 50, 3)
    assert frame.shape == (50, 80, 3)
    assert dashboard.preview_stats["front_tags"]["rotation_deg"] == 90


def test_disconnect_drops_inflight_encode_and_update_does_not_wait(dashboard):
    started, proceed = threading.Event(), threading.Event()
    frame = np.zeros((50, 80, 3), np.uint8)
    def render(data, incoming):
        started.set()
        assert proceed.wait(3)
        return incoming
    dashboard.set_renderer(render)
    dashboard.update(payload(), frame)
    def read_frame():
        try:
            return get(dashboard, "/frame/front_tags")
        except HTTPError as exc:
            return exc.code
    with ThreadPoolExecutor(max_workers=1) as executor:
        future = executor.submit(read_frame)
        assert started.wait(2)
        try:
            # This must return before the blocked renderer is released.
            dashboard.update(payload(False, error="Disconnected"))
            assert future.result(timeout=1) == 404
        finally:
            proceed.set()
    with dashboard.condition:
        dashboard.condition.wait_for(lambda: not dashboard.images, timeout=1)
    assert "front_tags" not in dashboard.images
    assert json.loads(get(dashboard, "/api/status"))["front_tags"]["connected"] is False


def test_preview_encodes_latest_pending_frame(dashboard):
    seen = []
    dashboard.set_renderer(lambda data, frame: (seen.append(data["frame_id"]) or frame))
    frame = np.zeros((12, 16, 3), np.uint8)
    for i in range(100):
        dashboard.update(payload(frame_id=i), frame)
    assert get(dashboard, "/frame/front_tags").startswith(b"\xff\xd8")
    assert seen == [99]


@pytest.fixture
def brio_driver(monkeypatch):
    """USB camera menu with a timer locked in auto mode and quantized readback."""
    device = dict(auto_exposure=3, exposure_time_absolute=300, writes=[])

    def run(source, action, *values):
        assert source == "/dev/video0"
        if action == "--list-ctrls-menus":
            auto, ticks = device["auto_exposure"], device["exposure_time_absolute"]
            flags = " flags=inactive" if auto != 1 else ""
            return f"""
auto_exposure 0x009a0901 (menu) : min=0 max=3 default=3 value={auto}
                1: Manual Mode
                3: Aperture Priority Mode
exposure_time_absolute 0x009a0902 (int) : min=5 max=2500 step=1 default=156 value={ticks}{flags}
exposure_dynamic_framerate 0x009a0903 (bool) : default=0 value=0
"""
        assert action == "--set-ctrl"
        device["writes"].append(values[0])
        for item in values[0].split(","):
            key, value = item.split("=")
            if key == "exposure_time_absolute":
                assert device["auto_exposure"] == 1
                if device.get("reject"):
                    raise RuntimeError("Sensor rejected exposure")
            device[key] = 128 if int(value) == 127 else int(value)
        return ""

    monkeypatch.setattr(controls, "_run", run)
    return device


@pytest.fixture
def brio_control(tmp_path, brio_driver):
    from custom_vision.config import load_config
    from custom_vision.control import RuntimeController

    path = tmp_path / "camera.yaml"
    shutil.copyfile("config/jetson-brio.yaml", path)
    return RuntimeController(path, lambda: pytest.fail("Live change restarted"), live_config=load_config(path))


def test_exposure_manual_startup_checks_inactive_timer_before_switching(brio_driver):
    with pytest.raises(ValueError):
        controls.apply_controls(0, {"auto_exposure": 1, "exposure_time_absolute": 3000})
    assert not brio_driver["writes"]
    saved = {"auto_exposure": 1, "exposure_time_absolute": 83, "exposure_dynamic_framerate": 0}
    assert controls.apply_controls(0, saved) == saved
    assert len(brio_driver["writes"]) == 2 and brio_driver["writes"][0] == "auto_exposure=1"


def test_manual_exposure_survives_driver_rounding_on_reopen(monkeypatch):
    calls = []

    def driver(source, values):
        calls.append(dict(values))
        key = "exposure_time_absolute"
        return dict(values, exposure_time_absolute=(values[key]//5 + 1)*5)
    monkeypatch.setattr(controls, "apply_controls", driver)
    saved = {"auto_exposure": 1, "exposure_time_absolute": 55, "exposure_dynamic_framerate": 0}
    for _ in range(2):
        assert controls.restore_controls(2, saved) == saved
    assert calls == [saved, {"exposure_time_absolute": 50}]*2


def test_exposure_rejects_bad_ticks_before_any_write(brio_control, brio_driver):
    view = brio_control.exposure("front_tags")
    assert (view["auto"], view["min"], view["max"], view["ticks"]) == (True, 5, 333, 300)
    for bad in (None, 4, 334, 5.0, True, "83"):
        with pytest.raises(ValueError):
            brio_control.exposure("intake_objects", {"auto": False, "ticks": bad})
    for bad in ({"auto": True, "ticks": 10}, {"auto": 0}, {"auto": False, "source": 1}):
        with pytest.raises(ValueError):
            brio_control.exposure("front_tags", bad)
    assert brio_driver["writes"] == []


def test_exposure_readback_shared_in_memory_on_disk_and_in_auto(brio_control, brio_driver):
    manual = brio_control.exposure("front_tags", {"auto": False, "ticks": 127})
    assert manual["ticks"] == 128 and not manual["restart_required"]
    assert manual["pipelines"] == ["front_tags", "intake_objects"]
    assert brio_control.exposure("intake_objects")["configured"] == manual["configured"]
    for cfg in (brio_control.live_config, brio_control.get_config()):
        assert all(p["camera"]["controls"] == {"auto_exposure": 1, "exposure_time_absolute": 128,
                                                "exposure_dynamic_framerate": 0} for p in cfg["pipelines"])
    brio_control.exposure("intake_objects", {"auto": True})
    for cfg in (brio_control.live_config, brio_control.get_config()):
        assert all(p["camera"]["controls"] == {"auto_exposure": 3, "exposure_dynamic_framerate": 0}
                   for p in cfg["pipelines"])


def test_exposure_rejects_unavailable_and_timing_verified_cameras(brio_control, brio_driver):
    for p in brio_control.live_config["pipelines"]:
        p["enabled"] = False
    with pytest.raises(ValueError):
        brio_control.exposure("front_tags", {"auto": True})
    brio_control.live_config["pipelines"][0]["enabled"] = True
    brio_control.live_config["pipelines"][1]["camera"]["capture_correction_verified"] = True
    with pytest.raises(ValueError):
        brio_control.exposure("front_tags", {"auto": True})
    assert brio_driver["writes"] == []


def test_exposure_rolls_back_on_disk_or_sensor_failure(brio_control, brio_driver, monkeypatch):
    original = brio_control.path.read_bytes()
    brio_driver["reject"] = True
    with pytest.raises(RuntimeError, match="rejected"):
        brio_control.exposure("front_tags", {"auto": False, "ticks": 80})
    assert brio_driver["auto_exposure"] == 3
    brio_driver["reject"] = False

    def disk_error(*args):
        raise OSError("Read only")

    monkeypatch.setattr("custom_vision.control.atomic_write", disk_error)
    with pytest.raises(OSError, match="Read only"):
        brio_control.exposure("front_tags", {"auto": False, "ticks": 80})
    assert brio_control.path.read_bytes() == original
    assert brio_driver["auto_exposure"] == 3
    assert brio_control.exposure("front_tags")["configured"] == {"auto_exposure": 3}


def test_live_exposure_http_requires_current_camera_token_and_origin(dashboard, brio_control, brio_driver):
    dashboard.controller = brio_control
    path = "/api/exposure/front_tags"
    change = {"auto": False, "ticks": 83, "boot_id": "abc"}
    for packet in (payload(False, input_kind="camera"), payload(input_kind="synthetic")):
        dashboard.update(packet)
        with pytest.raises(HTTPError) as exc:
            post(dashboard, path, change)
        assert exc.value.code == 409
    dashboard.update(payload(input_kind="camera", boot_id="abc"))
    assert json.loads(get(dashboard, path))["auto"]
    for kw in ({"token": False}, {"headers": {"Origin": "https://other.invalid"}}):
        with pytest.raises(HTTPError) as exc:
            post(dashboard, path, change, **kw)
        assert exc.value.code == 403
    with pytest.raises(HTTPError) as exc:
        post(dashboard, path, dict(change, boot_id="wrong"))
    assert exc.value.code == 409 and not brio_driver["writes"]
    assert post(dashboard, path, change)["ticks"] == 83
    assert not json.loads(get(dashboard, path))["auto"]


def test_dashboard_timing_window_measures_frames_and_expires_without_polling_side_effects(dashboard, monkeypatch):
    now = [1.]
    monkeypatch.setattr("custom_vision.dashboard.time.monotonic", lambda: now[0])
    for i in range(20):
        now[0] += .25
        dashboard.update(payload(boot_id="bench-a", latency_ms=i+1, dropped_frames=4+i//10))
    def recent():
        return json.loads(get(dashboard, "/api/field-view?timings=1"))["timings"].get("front_tags")
    assert recent() == {"samples": 20, "seconds": 4.75, "median_ms": 10.5, "p95_ms": 19.,
                        "max_ms": 20., "skipped": 1}
    assert "timings" not in dashboard.field_view()
    now[0] += 10.1
    assert recent() is None
    dashboard.update(payload(boot_id="bench-a", latency_ms=33.))
    dashboard.update(payload(boot_id="bench-b", latency_ms=7.))
    assert recent()["samples"] == 1 and recent()["max_ms"] == 7.
    dashboard.update(payload(False))
    assert recent() is None


def test_by_id_discovery_ignores_broken_or_nonvideo_links(tmp_path, monkeypatch):
    from custom_vision.device_controls import _aliases
    import custom_vision.device_controls as device
    (tmp_path / "cam").symlink_to(tmp_path / "video2")
    (tmp_path / "video2").touch()
    (tmp_path / "loop").symlink_to(tmp_path / "loop")
    (tmp_path / "other").symlink_to(tmp_path / "video2")
    (tmp_path / "gone").symlink_to(tmp_path / "video0")
    import re
    monkeypatch.setattr(device, "_DEVICE", re.compile(re.escape(str(tmp_path)) + r"/video\d+"))
    assert _aliases(tmp_path) == {str(tmp_path / "video2"): [str(tmp_path / "cam"), str(tmp_path / "other")]}


def test_manual_exposure_survives_stream_start_quantization(monkeypatch):
    state = {"auto": False, "ticks": 60}
    settings = {"source": 2, "fps": 30, "controls": {"auto_exposure": 1, "exposure_time_absolute": 55}}
    writes = []

    def apply(source, patch):
        assert source == settings["source"]
        writes.append(patch)
        state["ticks"] = patch["exposure_time_absolute"] + 5
        return dict(patch, exposure_time_absolute=state["ticks"])

    monkeypatch.setattr(controls, "exposure_state", lambda *_: state)
    monkeypatch.setattr(controls, "apply_controls", apply)
    assert controls.verify_stream_exposure(settings)
    assert [p["exposure_time_absolute"] for p in writes] == [55, 50]
    assert state["ticks"] == 55 and not controls.verify_stream_exposure(settings)
    state["auto"] = True
    settings["controls"]["auto_exposure"] = 3
    assert not controls.verify_stream_exposure(settings) and len(writes) == 2


def test_numeric_performance_download_follows_active_window(dashboard, monkeypatch):
    import csv
    import io
    import custom_vision.dashboard as module
    now = [10.]
    monkeypatch.setattr(module.time, "monotonic", lambda: now[0])
    dashboard.update(payload(boot_id="a", frame_id=1, latency_ms=30.))
    now[0] += 11
    dashboard.update(payload(boot_id="a", frame_id=2, latency_ms=15., detector_ms=14.,
                             valid_poses=3, detections=[{}]*3, private_note="PRIVATE"))
    now[0] += .25
    dashboard.update(dict(payload(boot_id="a", frame_id=4, latency_ms=6.1), pipeline="intake_objects",
                          detections=[{}, {}], ball_count=13, cluster_count=1, dropped_frames=8,
                          inference_timings={"cuda_preprocess":True, "inference_ms":4.8, "refine_regions":2,
                                             "refine_ms":5.2, "extra_fuel":11},
                          capture_decode={"decode_ms":3.2, "rejected_frames":1}))
    raw = get(dashboard, "/api/performance.csv").decode()
    assert "PRIVATE" not in raw
    a, b = list(csv.DictReader(io.StringIO(raw)))
    assert (a["frame_id"], a["age_ms"], a["valid_tag_poses"]) == ("2","250.0","3")
    assert a["jpeg_decode_ms"] == a["gpu_step_ms"] == ""
    assert (b["gpu_step_ms"], b["jpeg_decode_ms"], b["reader_skips_total"]) == ("4.8","3.2","8")
    assert (b["detections"], b["fuel_members"], b["fuel_clusters"]) == ("2","13","1")
    assert (b["jpeg_rejects_total"], b["refine_regions"], b["refine_ms"], b["extra_fuel"]) == ("1","2","5.2","11")
    dashboard.update(payload(False))
    assert b"front_tags" not in dashboard.performance_csv()
    now[0] += 11
    assert len(dashboard.performance_csv().splitlines()) == 1


def test_cached_first_uvc_readback_does_not_hide_late_shutter_change(monkeypatch):
    cam = {"source": 2, "fps": 30, "controls": {"auto_exposure": 1, "exposure_time_absolute": 55}}
    states = iter([{"auto": False, "ticks": 55}, {"auto": False, "ticks": 60}])
    writes = []
    monkeypatch.setattr(controls, "exposure_state", lambda *_: next(states))
    monkeypatch.setattr(controls, "restore_controls", lambda s, c: writes.append((s, c)))
    assert controls.verify_stream_exposure(cam)
    assert writes == [(2, cam["controls"])]


@pytest.mark.parametrize("gain, expected", [(112,[110,112]), (2,[4,2]), (256,[254,256])])
def test_gain_is_latched_inside_advertised_limits_before_images_publish(monkeypatch, gain, expected):
    writes = []
    def run(source, action, *values):
        assert source == "/dev/video2"
        if action == "--list-ctrls-menus":
            return f"gain 0x00980913 (int) : min=2 max=256 step=2 default=64 value={gain}"
        assert action == "--set-ctrl"
        writes.append(int(values[0].split("=")[1]))
        return ""
    monkeypatch.setattr(controls, "_run", run)
    monkeypatch.setattr(controls, "exposure_state", lambda *_: dict(auto=False, ticks=55))
    camera = {"source": 2, "fps":30, "controls": {"auto_exposure":1, "exposure_time_absolute":55, "gain":gain}}
    assert controls.verify_stream_exposure(camera)
    assert writes == expected
    writes.clear()
    camera["controls"]["auto_exposure"] = 3
    assert not controls.verify_stream_exposure(camera)
    assert not writes
    with pytest.raises(ValueError):
        controls.latch_manual_gain(2, 113)
    assert not writes


def test_failed_gain_step_still_restores_saved_value(monkeypatch):
    writes = []
    def run(source, action, *values):
        if action == "--list-ctrls-menus":
            return "gain 0x00980913 (int) : min=0 max=255 step=1 default=64 value=112"
        writes.append(values[0])
        if values[0] == "gain=111":
            raise RuntimeError("camera refused gain")
    monkeypatch.setattr(controls, "_run", run)
    with pytest.raises(RuntimeError, match="refused"):
        controls.latch_manual_gain(2,112)
    assert writes == ["gain=111","gain=112"]
