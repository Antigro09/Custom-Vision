"""Runtime contracts tested without a physical camera or robot network."""

import copy
import json
import socket
import threading
import time
from urllib.error import HTTPError
from urllib.request import urlopen

import numpy as np
import pytest
import yaml

from custom_vision import app
from custom_vision.camera import LatestFrameCapture
from custom_vision.config import load_config
from custom_vision.dashboard import Dashboard
from custom_vision.publisher import Publisher


def write_config(tmp_path, value):
    path = tmp_path / "vision.yaml"
    path.write_text(yaml.safe_dump(value))
    return path


def base_config():
    return {"pipelines": [{"name": "front_tags", "type": "apriltag",
                           "camera": {"source": 0}, "settings": {}}]}


def test_config_resolves_inputs_relative_to_yaml(tmp_path):
    calibration = {"fx": 800, "fy": 800, "cx": 640, "cy": 400,
                   "dist_coeffs": [0, 0, 0, 0, 0]}
    (tmp_path / "camera.json").write_text(json.dumps(calibration))
    config = base_config()
    pipeline = config["pipelines"][0]
    pipeline["camera"]["source"] = "recording.avi"
    pipeline["calibration"] = "camera.json"
    pipeline["settings"]["model_path"] = "models/game_piece.onnx"
    result = load_config(write_config(tmp_path, config))
    actual = result["pipelines"][0]
    assert actual["camera"]["source"] == str(tmp_path / "recording.avi")
    assert actual["settings"]["model_path"] == str(tmp_path / "models/game_piece.onnx")
    assert actual["calibration_data"] == calibration
    assert result["networktables"]["enabled"] is False


@pytest.mark.parametrize("team", [None, True, 0, -1, "1086", 100000])
def test_enabled_networktables_requires_valid_destination(tmp_path, team):
    config = base_config()
    config["networktables"] = {"enabled": True, "team": team}
    with pytest.raises(ValueError, match="team"):
        load_config(write_config(tmp_path, config))


def test_duplicate_names_rejected(tmp_path):
    config = base_config()
    config["pipelines"].append(copy.deepcopy(config["pipelines"][0]))
    with pytest.raises(ValueError, match="unique"):
        load_config(write_config(tmp_path, config))


@pytest.mark.parametrize("camera", [
    {"backend": "invalid"}, {"fourcc": "MJPEG"}, {"width": True},
    {"height": 720.5}, {"source": -1},
])
def test_invalid_camera_settings_rejected_before_capture(tmp_path, camera):
    config = base_config()
    config["pipelines"][0]["camera"].update(camera)
    with pytest.raises(ValueError):
        load_config(write_config(tmp_path, config))


@pytest.mark.parametrize('metadata', [
    {'capture_correction_verified': 1}, {'capture_correction_verified': 'false'},
    {'capture_correction_uncertainty_ms': -1}, {'capture_correction_uncertainty_ms': True},
    {'capture_correction_uncertainty_ms': float('nan')},
    {'capture_correction_uncertainty_ms': float('inf')},
])
def test_capture_correction_metadata_rejects_invalid_values(tmp_path, metadata):
    config = base_config()
    config['pipelines'][0]['camera'].update(metadata)
    with pytest.raises(ValueError, match='capture_correction'):
        load_config(write_config(tmp_path, config))


def test_capture_correction_verification_is_independent_of_numeric_offset(tmp_path):
    config = base_config()
    camera = load_config(write_config(tmp_path, config))['pipelines'][0]['camera']
    assert camera['capture_correction_verified'] is False
    assert camera['capture_correction_uncertainty_ms'] is None
    config['pipelines'][0]['camera'].update(capture_latency_offset_ms=0,
        capture_correction_verified=True, capture_correction_uncertainty_ms=0)
    measured = load_config(write_config(tmp_path, config))['pipelines'][0]['camera']
    assert measured['capture_correction_verified'] is True
    assert measured['capture_correction_uncertainty_ms'] == 0
    config['pipelines'][0]['camera'].update(capture_latency_offset_ms=12,
        capture_correction_verified=False, capture_correction_uncertainty_ms=None)
    unverified = load_config(write_config(tmp_path, config))['pipelines'][0]['camera']
    assert unverified['capture_latency_offset_ms'] == 12
    assert unverified['capture_correction_verified'] is False


class RecordingPublisher:
    def __init__(self):
        self.payloads = []
        self.closed = False

    def publish(self, payload):
        self.payloads.append(copy.deepcopy(payload))

    def close(self):
        self.closed = True


class FakeCamera:
    def __init__(self, reads):
        self.reads = iter(reads)
        self.released = False

    def read(self):
        return next(self.reads)

    def release(self):
        self.released = True


class FakeDetector:
    def process(self, frame):
        return [{"id": 7, "center": [16, 12]}]


def fake_runtime(*, max_frames=1):
    """Exercise capture/publication without importing an inference backend."""
    runtime = app.Runtime.__new__(app.Runtime)
    runtime.config = base_config()
    pipeline = runtime.config["pipelines"][0]
    runtime.stop = threading.Event()
    runtime.max_frames = max_frames
    runtime.threads = []
    runtime.closed = False
    runtime.had_error = False
    runtime.lock = threading.RLock()
    runtime.states = {pipeline["name"]: {"last_frame": time.monotonic(),
                                        "frame_id": 0, "failed": False}}
    runtime.groups = {"0": [(pipeline, FakeDetector())]}
    runtime.publisher = RecordingPublisher()
    runtime.dashboard = None
    return runtime


def test_camera_failure_clears_previous_target(monkeypatch):
    runtime = fake_runtime(max_frames=2)
    camera = FakeCamera([(True, np.zeros((24, 32, 3), np.uint8)), (False, None)])
    monkeypatch.setattr(app, "open_camera", lambda _: camera)
    runtime.camera_worker(runtime.groups["0"])
    first, failed = runtime.publisher.payloads
    assert first["connected"] and first["detections"][0]["id"] == 7
    assert failed["connected"] is False
    assert failed["detections"] == []
    assert "Camera read failed" in failed["error"]
    assert camera.released


def test_frame_timings_survive_pose_only_localization_and_poi_precedes_field_pose(monkeypatch):
    runtime = fake_runtime()
    cfg = runtime.groups['0'][0][0]
    cfg['settings']['pose_device'] = 'cuda'
    raw = {'id': 7, 'center': [16, 12], 'pose_valid': True,
           'pose_attempted': True, 'pose_source': 'single_tag_cuda_ippe'}
    calls = []

    class Detector:
        last_timings = {'detect_ms': 8., 'pose_ms': .4, 'total_ms': 8.4}

        def process(self, frame):
            return [raw]

    detector = Detector()

    class POI:
        def process(self, detections, shape, captured):
            assert detections[0]['pose_source'] == 'single_tag_cuda_ippe'
            calls.append('poi')
            return {'valid': False, 'targets': [], 'invalid_reason': 'test_fixture'}

    class Localizer:
        def enrich(self, detections, shape):
            calls.append('localization')
            # A native pose-only fallback overwrites the native timing record.
            detector.last_timings = {'detect_ms': 0., 'pose_ms': .3, 'total_ms': .3}
            return {'detections': [dict(raw, pose_source='field_layout_multitag', pose_device='cpu')],
                    'localization': {'valid': True, 'pose_device': 'cpu'}}

    detector.poi, detector.localization = POI(), Localizer()
    runtime.groups['0'] = [(cfg, detector)]
    camera = FakeCamera([(True, np.zeros((24, 32, 3), np.uint8))])
    monkeypatch.setattr(app, 'open_camera', lambda _: camera)
    runtime.camera_worker(runtime.groups['0'])
    [payload] = runtime.publisher.payloads
    assert calls == ['poi', 'localization']
    assert payload['pose_device'] == 'cuda'
    assert payload['localization']['pose_device'] == 'cpu'
    assert payload['native_timings']['detect_ms'] == 8.
    assert payload['native_timings']['pose_ms'] == .4


@pytest.mark.parametrize('pipeline_type,mode', [('object', '3d'), ('apriltag', '2d')])
def test_no_pose_execution_is_reported_when_not_run(monkeypatch, pipeline_type, mode):
    runtime = fake_runtime()
    cfg = runtime.groups['0'][0][0]
    cfg['type'] = pipeline_type
    cfg['settings'].update(mode=mode, pose_device='cuda')
    camera = FakeCamera([(True, np.zeros((24, 32, 3), np.uint8))])
    monkeypatch.setattr(app, 'open_camera', lambda _: camera)
    runtime.camera_worker(runtime.groups['0'])
    [payload] = runtime.publisher.payloads
    assert payload['pose_device'] == 'none'


def test_error_clears_fps_pose_device_and_poi():
    runtime = fake_runtime()
    cfg = runtime.groups['0'][0][0]
    runtime.emit(cfg, 3, time.monotonic(), [{'id': 7}], error='Camera unavailable',
                 extras={'fps': 55., 'pose_device': 'cuda', 'poi': {'valid': True},
                         'detections': [{'id': 9}], 'connected': True, 'error': None,
                         'localization': {'valid': True, 'field_to_robot': {'translation_m': [1, 2, 3]}},
                         'objects': {'valid': True, 'targets': [{'track_id': 1}], 'selected_track_id': 1}})
    [payload] = runtime.publisher.payloads
    assert payload['fps'] == 0.
    assert payload['pose_device'] == 'none'
    assert payload['poi']['valid'] is False
    assert payload['poi']['targets'] == []
    assert payload['connected'] is False and payload['error'] == 'Camera unavailable'
    assert payload['detections'] == []
    assert payload['localization']['valid'] is False
    assert payload['localization']['field_to_robot'] is None
    assert payload['localization']['field_to_camera'] is None
    assert payload['objects']['valid'] is False
    assert payload['objects']['targets'] == []
    assert payload['objects']['selected_track_id'] is None


def test_deferred_cuda_fallback_is_included_in_runtime_pose_provenance(monkeypatch):
    runtime = fake_runtime()
    cfg = runtime.groups['0'][0][0]
    cfg['settings']['pose_device'] = 'cuda'

    class Localizer:
        def enrich(self, detections, shape):
            return {'detections': [], 'localization': {'valid': False, 'pose_device': 'cpu',
                    'single_tag_fallback': {'calls': 1, 'devices': ['cuda'], 'pose_ms': .7}}}

    class Detector(FakeDetector):
        last_timings = {'detect_ms': 8., 'pose_ms': .01}
        localization = Localizer()

    runtime.groups['0'] = [(cfg, Detector())]
    monkeypatch.setattr(app, 'open_camera', lambda _: FakeCamera([(True, np.zeros((24, 32, 3), np.uint8))]))
    runtime.camera_worker(runtime.groups['0'])
    [payload] = runtime.publisher.payloads
    assert payload['pose_device'] == 'cuda'
    assert payload['single_tag_pose_ms'] == pytest.approx(.71)
    assert payload['native_timings']['pose_ms'] == .01


def test_processed_fps_uses_frame_intervals_not_latency(monkeypatch):
    runtime = fake_runtime(max_frames=3)
    clock = [100.]

    class Camera:
        def read(self):
            clock[0] += .020
            return True, np.zeros((24, 32, 3), np.uint8)

        def release(self):
            pass

    monkeypatch.setattr(app, 'open_camera', lambda _: Camera())
    monkeypatch.setattr(app.time, 'monotonic', lambda: clock[0])
    runtime.camera_worker(runtime.groups['0'])
    assert [p['fps'] for p in runtime.publisher.payloads] == pytest.approx([0., 50., 50.])
    assert all(p['latency_ms'] == 0. for p in runtime.publisher.payloads)


def test_slow_inference_cannot_publish_expired_target(monkeypatch):
    runtime = fake_runtime()
    clock = [100.0]
    camera = FakeCamera([(True, np.zeros((24, 32, 3), np.uint8))])

    class SlowDetector:
        def process(self, frame):
            clock[0] += 0.6
            return [{"id": 7, "center": [16, 12]}]

    runtime.groups["0"][0] = (runtime.groups["0"][0][0], SlowDetector())
    monkeypatch.setattr(app.time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(app, "open_camera", lambda _: camera)
    runtime.camera_worker(runtime.groups["0"])
    [payload] = runtime.publisher.payloads
    assert payload["connected"] is False
    assert payload["detections"] == []
    assert "500 ms" in payload["error"]


def test_watchdog_clears_target_while_camera_read_is_blocked(monkeypatch):
    runtime = fake_runtime(max_frames=2)
    allow_read = threading.Event()
    captured_target = threading.Event()
    got_watchdog = threading.Event()
    camera = FakeCamera([(True, np.zeros((24, 32, 3), np.uint8))])
    original_publish = runtime.publisher.publish

    def publish(payload):
        original_publish(payload)
        if payload["detections"]:
            captured_target.set()
        if payload["error"] == "No fresh frame within 500 ms":
            got_watchdog.set()
            allow_read.set()

    reads = [0]

    def read():
        reads[0] += 1
        if reads[0] == 1:
            return True, np.zeros((24, 32, 3), np.uint8)
        allow_read.wait(3)
        return False, None

    camera.read = read
    runtime.publisher.publish = publish
    monkeypatch.setattr(app, "open_camera", lambda _: camera)
    runner = threading.Thread(target=runtime.run)
    try:
        runner.start()
        assert captured_target.wait(2)
        assert got_watchdog.wait(2)
    finally:
        allow_read.set()
        runtime.stop.set()
        runner.join(timeout=3)
    assert not runner.is_alive()
    assert runtime.publisher.closed
    final = runtime.publisher.payloads[-1]
    assert final["connected"] is False and final["detections"] == []
    assert final["error"] == "Runtime stopped"
    assert camera.released


def test_stop_during_capture_does_not_publish_new_targets(monkeypatch):
    runtime = fake_runtime()

    class StopDuringRead(FakeCamera):
        def read(self):
            runtime.stop.set()
            return True, np.zeros((24, 32, 3), np.uint8)

    camera = StopDuringRead([])
    monkeypatch.setattr(app, "open_camera", lambda _: camera)
    runtime.camera_worker(runtime.groups["0"])
    assert not any(payload["detections"] for payload in runtime.publisher.payloads)
    assert camera.released


def test_latest_capture_overwrites_unconsumed_frames():
    first = np.full((8, 8, 3), 10, np.uint8)
    newest = np.full((8, 8, 3), 20, np.uint8)
    drained = threading.Event()
    end_input = threading.Event()

    class BatchCamera(FakeCamera):
        def read(self):
            try:
                return super().read()
            except StopIteration:
                # Starting the third read proves both queued frames were received.
                drained.set()
                end_input.wait(3)
                return False, None

    camera = BatchCamera([(True, first), (True, newest)])
    capture = LatestFrameCapture(camera)
    try:
        assert drained.wait(2)
        ok, delivered = capture.read()
        assert ok
        np.testing.assert_array_equal(delivered, newest)
        assert capture.last_capture_monotonic > 0
    finally:
        end_input.set()
        capture.release()
    assert camera.released
    assert not capture.thread.is_alive()


def test_latest_capture_failure_blocks_buffered_stale_frame():
    camera = FakeCamera([(True, np.full((8, 8, 3), 20, np.uint8)), (False, None)])
    capture = LatestFrameCapture(camera)
    try:
        capture.thread.join(timeout=2)
        assert not capture.thread.is_alive()
        # The successful frame was never consumed, but must not survive failure.
        ok, delivered = capture.read()
        assert ok is False
        assert delivered is None
        assert camera.released
    finally:
        capture.release()


def test_hung_reader_refuses_release_and_runtime_never_reopens_device(monkeypatch):
    entered = threading.Event()
    unblock = threading.Event()
    release_threads = []

    class BlockingCamera:
        def read(self):
            entered.set()
            unblock.wait(5)
            return False, None

        def release(self):
            release_threads.append(threading.current_thread())

    capture = LatestFrameCapture(BlockingCamera())
    original_release = capture.release
    # Keep the timeout path real while shortening only the shutdown join budget.
    monkeypatch.setattr(capture, 'release', lambda: original_release(timeout=.01))
    runtime = fake_runtime(max_frames=0)
    runtime.restart_requested = True
    opened = []

    def open_camera(_):
        opened.append(True)
        return capture

    monkeypatch.setattr(app, 'open_camera', open_camera)
    try:
        assert entered.wait(1)
        result = runtime.run()
        assert result == 1
        assert opened == [True]
        assert runtime.capture_shutdown_failed is True
        assert runtime.stop.is_set()
        assert runtime.restart_requested is False
        assert capture.thread.is_alive()
        assert release_threads == [], 'Only the blocked reader may release the device'
        runtime.request_restart()
        assert runtime.restart_requested is False
    finally:
        unblock.set()
        assert original_release(timeout=1)
    assert release_threads == [capture.thread]
    assert runtime.publisher.closed
    assert not any(item['detections'] for item in runtime.publisher.payloads)


def test_delayed_emit_cannot_revive_target_cleared_by_watchdog(monkeypatch):
    runtime = fake_runtime()
    clock = [100.0]
    waiting = threading.Event()
    inner_lock = threading.RLock()

    class ObservedLock:
        def __enter__(self):
            if threading.current_thread().name == 'delayed-emitter':
                waiting.set()
            inner_lock.acquire()
        def __exit__(self, *_):
            inner_lock.release()

    runtime.lock = ObservedLock()
    monkeypatch.setattr(app.time, 'monotonic', lambda: clock[0])
    cfg = runtime.config['pipelines'][0]
    stale_pose = {'localization': {'valid': True, 'field_to_robot': {'translation_m': [1, 2, 3]}}}
    emitter = threading.Thread(target=lambda: runtime.emit(cfg, 3, 100., [{'id': 7}], extras=stale_pose),
                               name='delayed-emitter')
    with runtime.lock:
        emitter.start()
        assert waiting.wait(1)
        clock[0] = 100.6
        runtime.emit(cfg, 3, 100., [], error='No fresh frame within 500 ms')
    emitter.join(timeout=1)
    assert not emitter.is_alive()
    assert len(runtime.publisher.payloads) == 1
    for result in runtime.publisher.payloads:
        assert result['connected'] is False
        assert result['detections'] == []
        assert result['localization']['valid'] is False
    assert runtime.publisher.payloads[-1]['latency_ms'] == pytest.approx(600.)
    assert runtime.publisher.payloads[-1]['error'] == 'No fresh frame within 500 ms'


def test_same_capture_cannot_revive_after_invalidation_even_if_clock_looks_fresh(monkeypatch):
    runtime = fake_runtime()
    cfg = runtime.config['pipelines'][0]
    monkeypatch.setattr(app.time, 'monotonic', lambda: 100.)
    runtime.emit(cfg, 0, 100., [{'id': 7}])
    runtime.emit(cfg, 0, 100., [], error='No fresh frame within 500 ms')
    runtime.emit(cfg, 0, 100., [{'id': 7}])
    assert len(runtime.publisher.payloads) == 2
    assert runtime.publisher.payloads[-1]['connected'] is False
    assert runtime.states[cfg['name']]['failed'] is True


def test_camera_error_then_new_capture_can_recover_at_same_frame_counter(monkeypatch):
    runtime = fake_runtime()
    cfg = runtime.config['pipelines'][0]
    clock = [100.]
    monkeypatch.setattr(app.time, 'monotonic', lambda: clock[0])
    runtime.emit(cfg, 0, 100., [], error='Camera read failed')
    clock[0] = 100.02
    runtime.emit(cfg, 0, clock[0], [{'id': 7}])
    assert len(runtime.publisher.payloads) == 2
    assert runtime.publisher.payloads[-1]['connected'] is True
    assert runtime.publisher.payloads[-1]['detections'] == [{'id': 7}]


def test_reload_immediately_invalidates_and_shutdown_keeps_capture_identity(monkeypatch):
    runtime = fake_runtime()
    cfg = runtime.config['pipelines'][0]
    clock = [100.]
    monkeypatch.setattr(app.time, 'monotonic', lambda: clock[0])
    runtime.emit(cfg, 4, 100., [{'id': 7}])
    clock[0] = 100.2
    runtime.request_restart()
    reloading = runtime.publisher.payloads[-1]
    assert runtime.restart_requested and runtime.stop.is_set()
    assert reloading['error'] == 'Runtime reload requested'
    assert reloading['frame_id'] == 4 and reloading['capture_monotonic_us'] == 100000000
    assert reloading['detections'] == []
    runtime.run()
    shutdown = runtime.publisher.payloads[-1]
    assert shutdown['error'] == 'Runtime stopped'
    assert shutdown['frame_id'] == 4 and shutdown['capture_monotonic_us'] == 100000000
    assert runtime.publisher.closed


def test_runtime_preserves_full_precision_and_independent_timing_metadata(monkeypatch):
    runtime = fake_runtime()
    cfg = runtime.config['pipelines'][0]
    cfg['camera'].update(capture_latency_offset_ms=0, capture_correction_verified=True,
                         capture_correction_uncertainty_ms=0)
    monkeypatch.setattr(app.time, 'monotonic', lambda: 100.)
    detection = {'id': 7, 'tx_deg': 0.123456789}
    runtime.emit(cfg, 0, 100., [detection], extras={'localization': {'valid': False},
                 'poi': {'valid': True, 'targets': [{'camera_translation_m': [1.123456789, 0., 0.]}]}})
    [payload] = runtime.publisher.payloads
    assert payload['detections'][0]['tx_deg'] == 0.123456789
    assert payload['poi']['valid'] is True and payload['localization']['valid'] is False
    assert payload['poi']['targets'][0]['camera_translation_m'][0] == 1.123456789
    assert payload['timing'] == {'clock_domain': 'nt_server', 'timestamp_unit': 'us',
        'capture_event': 'host_frame_read_complete', 'capture_correction_verified': True,
        'capture_correction_uncertainty_ms': 0}
    assert payload['calibration_revision'] is None
    assert payload['mount_revision'] is None
    assert payload['field_layout_revision'] is None


def test_new_runtime_changes_boot_and_revision_when_geometry_configuration_changes(monkeypatch):
    monkeypatch.setattr(app, 'make_detector', lambda *_: FakeDetector())
    config = base_config()
    config.update(networktables={'enabled': False}, dashboard={'enabled': False})
    config['pipelines'][0]['robot_to_camera'] = {
        'translation_m': [0.2, 0., 0.3], 'rotation_rpy_deg': [0., 15., 0.]}
    first = app.Runtime(copy.deepcopy(config))
    config['pipelines'][0]['robot_to_camera']['translation_m'][0] = 0.21
    second = app.Runtime(config)
    try:
        assert first.boot_id != second.boot_id
        assert first.revisions['front_tags']['mount_revision'] != second.revisions['front_tags']['mount_revision']
        assert first.revisions['front_tags']['calibration_revision'] is None
        assert second.revisions['front_tags']['calibration_revision'] is None
    finally:
        first.publisher.close()
        second.publisher.close()


def payload(*, connected=True, detections=None):
    return {"schema_version": 1, "pipeline": "front_tags", "type": "apriltag",
            "connected": connected, "frame_id": 1, "latency_ms": 5.0,
            "detections": detections if detections is not None else [{"id": 7}],
            "error": None if connected else "Camera disconnected"}


def test_dashboard_removes_disconnected_preview():
    dashboard = Dashboard({"host": "127.0.0.1", "port": 0})
    address = "http://127.0.0.1:%d" % dashboard.server.server_port
    try:
        dashboard.update(payload(), np.zeros((24, 32, 3), np.uint8))
        with urlopen(address + "/frame/front_tags", timeout=2) as response:
            assert response.headers["Content-Type"] == "image/jpeg"
            assert response.read().startswith(b"\xff\xd8")
        dashboard.update(payload(connected=False, detections=[]))
        with urlopen(address + "/api/status", timeout=2) as response:
            status = json.load(response)
            assert status["front_tags"]["connected"] is False
            assert status["front_tags"]["detections"] == []
        with pytest.raises(HTTPError) as error:
            urlopen(address + "/frame/front_tags", timeout=2)
        assert error.value.code == 404
    finally:
        dashboard.close()


def unused_port():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def wait_until(predicate, timeout=3):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.01)
    return False


def test_nt4_round_trip_clears_all_target_topics(tmp_path):
    ntcore = pytest.importorskip("ntcore")
    server = ntcore.NetworkTableInstance.create()
    publisher = Publisher({"enabled": False})
    subscriptions = []
    try:
        port = unused_port()
        server.startServer(str(tmp_path / "nt.json"), "127.0.0.1", 0, port)
        publisher.instance = ntcore.NetworkTableInstance.create()
        publisher.instance.setServer("127.0.0.1", port)
        publisher.instance.startClient4("custom-vision-test")
        table = server.getTable("/CustomVision/front_tags")
        result = table.getStringTopic("result").subscribe("")
        connected = table.getBooleanTopic("connected").subscribe(False)
        has_target = table.getBooleanTopic("has_target").subscribe(False)
        count = table.getIntegerTopic("count").subscribe(-1)
        ids = table.getIntegerArrayTopic("tag_ids").subscribe([])
        subscriptions.extend([result, connected, has_target, count, ids])
        assert wait_until(publisher.instance.isConnected), "Local NT4 connection failed"
        publisher.publish(payload())
        assert wait_until(lambda: count.get() == 1 and list(ids.get()) == [7])
        assert wait_until(lambda: connected.get() and has_target.get())
        assert json.loads(result.get())["detections"] == [{"id": 7}]
        publisher.publish(payload(connected=False, detections=[]))
        assert wait_until(lambda: count.get() == 0 and list(ids.get()) == []
                          and not has_target.get() and not connected.get())
        assert wait_until(lambda: json.loads(result.get())["detections"] == [])
    finally:
        publisher.close()
        for subscription in subscriptions:
            subscription.close()
        server.stopServer()
        ntcore.NetworkTableInstance.destroy(server)


def test_nt4_object_selection_round_trip_and_stale_clear(tmp_path):
    ntcore = pytest.importorskip('ntcore')
    server = ntcore.NetworkTableInstance.create()
    publisher = Publisher({'enabled': False})
    subscriptions = []
    try:
        port = unused_port()
        server.startServer(str(tmp_path / 'objects-nt.json'), '127.0.0.1', 0, port)
        publisher.instance = ntcore.NetworkTableInstance.create()
        publisher.instance.setServer('127.0.0.1', port)
        publisher.instance.startClient4('object-contract-test')
        table = server.getTable('/CustomVision/intake_objects')
        result = table.getStringTopic('result').subscribe('')
        valid = table.getBooleanTopic('target_valid').subscribe(False)
        track = table.getIntegerTopic('selected_track_id').subscribe(0)
        position = table.getDoubleArrayTopic('selected_target_robot').subscribe([])
        approach = table.getDoubleArrayTopic('approach_robot_xy').subscribe([])
        subscriptions.extend([result, valid, track, position, approach])
        assert wait_until(publisher.instance.isConnected)
        target = {'valid':True,'observed':True,'track_id':8,'translation_m':[1.2,-.2,.05],
                  'approach':{'translation_m':[.6,-.2,0]}}
        data = payload()
        data.update(pipeline='intake_objects', type='object',
                    detections=[{'class_id':0,'robot_relative':target}],
                    objects={'valid':True,'targets':[target],'selected_target':target,'selected_track_id':8})
        publisher.publish(data)
        assert wait_until(lambda: valid.get() and track.get()==8 and list(position.get())==[1.2,-.2,.05])
        assert wait_until(lambda: list(approach.get())==[.6,-.2])
        assert wait_until(lambda: bool(result.get()))
        packet = json.loads(result.get())
        assert packet['objects']['targets'][0]['track_id']==packet['objects']['selected_track_id']==8
        assert packet['detections'][0]['robot_relative']=={'valid':True,'track_id':8}
        assert 'selected_target' not in packet['objects']
        # The watchdog emits no object extras when a camera stops producing fresh frames.
        stale = payload(connected=False, detections=[])
        stale.update(pipeline='intake_objects', type='object', error='No fresh frame within 100 ms')
        publisher.publish(stale)
        assert wait_until(lambda: not valid.get() and track.get()==0 and list(position.get())==[] and list(approach.get())==[])
        assert wait_until(lambda: json.loads(result.get())['connected'] is False)
    finally:
        publisher.close()
        for subscription in subscriptions: subscription.close()
        server.stopServer()
        ntcore.NetworkTableInstance.destroy(server)


def test_uvc_aliases_share_one_reader_and_reject_conflicting_modes(monkeypatch):
    monkeypatch.setattr(app, 'make_detector', lambda *_: FakeDetector())
    config=base_config()
    config.update(networktables={'enabled':False},dashboard={'enabled':False})
    second=copy.deepcopy(config['pipelines'][0])
    second.update(name='rear_tags')
    second['camera']['source']='/dev/video0'
    config['pipelines'].append(second)
    app.validate_runtime(config)
    runtime=app.Runtime(config)
    assert len(runtime.groups)==1
    assert len(next(iter(runtime.groups.values())))==2
    runtime.publisher.close()
    second['camera']['fps']=60
    with pytest.raises(ValueError,match='identical camera settings'):
        app.validate_runtime(config)


@pytest.mark.parametrize("bad", [True, 0, 1.5, 3, "2"])
def test_brio_driver_buffers_are_small_bounded_integers(tmp_path, bad):
    cfg = base_config()
    cfg["pipelines"][0]["camera"].update(backend="v4l2", v4l2_buffers=bad)
    with pytest.raises(ValueError, match="v4l2_buffers"):
        load_config(write_config(tmp_path, cfg))


def test_buffer_control_only_for_uvc_and_parallel_switch_requires_bool(tmp_path):
    cfg = base_config()
    cfg["pipelines"][0]["camera"].update(backend="gstreamer", v4l2_buffers=2)
    with pytest.raises(ValueError, match="V4L2"):
        load_config(write_config(tmp_path, cfg))
    cfg["pipelines"][0]["camera"].update(backend="v4l2", source="recording.mp4")
    with pytest.raises(ValueError, match="V4L2"):
        load_config(write_config(tmp_path, cfg))
    cfg["pipelines"][0]["camera"]["source"] = 0
    cfg["parallel_pair"] = "no"
    with pytest.raises(ValueError, match="parallel_pair"):
        load_config(write_config(tmp_path, cfg))


@pytest.mark.parametrize("slots", [None, 1, 2])
def test_driver_slots_do_not_create_an_application_queue(monkeypatch, slots):
    props = {}
    cap = FakeCamera([])
    cap.isOpened = lambda: True
    cap.set = lambda k, v: props.update({k: v}) or True
    monkeypatch.setattr(app, "physical_device", lambda *_: None)
    monkeypatch.setattr(app.cv2, "VideoCapture", lambda *_: cap)
    monkeypatch.setattr(app, "LatestFrameCapture", lambda c: ("latest", c))
    settings = dict(source=0, backend="v4l2", width=1280, height=720, fps=30)
    if slots is not None:
        settings["v4l2_buffers"] = slots
    assert app.open_camera(settings) == ("latest", cap)
    assert props[app.cv2.CAP_PROP_BUFFERSIZE] == (slots or 1)


def shared_runtime(monkeypatch, tags, objects, frames, *, reverse=False, overlap=True):
    cfg = base_config()
    cfg["parallel_pair"] = overlap
    cfg["networktables"] = {"enabled": False}
    cfg["dashboard"] = {"enabled": False}
    cfg["pipelines"].append(dict(name="fuel", type="object", camera={"source": 0},
                                  settings={"backend": "tensorrt"}))
    if reverse:
        cfg["pipelines"].reverse()
    monkeypatch.setattr(app, "make_detector", lambda p, _: tags if p["type"] == "apriltag" else objects)
    camera = FakeCamera((True, frame) for frame in frames)
    opened = []
    monkeypatch.setattr(app, "open_camera", lambda _: opened.append(camera) or camera)
    rt = app.Runtime(cfg, max_frames=len(frames))
    rt.publisher.close()
    rt.publisher = RecordingPublisher()
    assert len(rt.groups) == 1
    rt.camera_worker(next(iter(rt.groups.values())))
    assert opened == [camera] and camera.released
    return rt


@pytest.mark.parametrize("reverse", [False, True])
def test_shared_pair_overlaps_on_identical_images_and_joins_each_frame(monkeypatch, reverse):
    frames = [np.full((64, 64, 3), i, np.uint8) for i in range(6)]
    barrier = threading.Barrier(2)
    done = []

    class Detector:
        def process(self, frame):
            number = int(frame[0, 0, 0])
            assert frame is frames[number]
            assert len(done) == 2 * number
            barrier.wait(timeout=2)
            done.append(number)
            return []

    rt = shared_runtime(monkeypatch, Detector(), Detector(), frames, reverse=reverse)
    assert not rt.had_error
    assert done == [i for i in range(len(frames)) for _ in range(2)]
    packets = rt.publisher.payloads
    assert len(packets) == 2 * len(frames)
    for i in range(len(frames)):
        pair = packets[2*i:2*i+2]
        assert {p["pipeline"] for p in pair} == {"fuel", "front_tags"}
        assert {p["frame_id"] for p in pair} == {i}
        assert len({p["capture_monotonic_us"] for p in pair}) == 1
        assert all(p["connected"] for p in pair)


@pytest.mark.parametrize("failed", ["front_tags", "fuel"])
def test_paired_failure_clears_one_pipeline_and_next_pair_recovers(monkeypatch, failed):
    class Fault:
        def process(self, frame):
            if not frame.any():
                raise RuntimeError("test detector unavailable")
            return []

    tags, fuel = (Fault(), FakeDetector()) if failed == "front_tags" else (FakeDetector(), Fault())
    frames = [np.full((24, 32, 3), i, np.uint8) for i in range(2)]
    rt = shared_runtime(monkeypatch, tags, fuel, frames)
    errors = [p for p in rt.publisher.payloads if not p["connected"]]
    assert len(rt.publisher.payloads) == 4 and len(errors) == 1
    assert errors[0]["pipeline"] == failed and errors[0]["frame_id"] == 0
    assert errors[0]["detections"] == [] and not errors[0]["objects"]["valid"]
    assert rt.had_error


def test_pair_remains_serial_unless_enabled(monkeypatch):
    calls = []
    class Detector:
        def process(self, frame):
            calls.append(threading.current_thread())
            return []

    rt = shared_runtime(monkeypatch, Detector(), Detector(), [np.zeros((20, 20, 3), np.uint8)], overlap=False)
    assert calls == [threading.current_thread()] * 2
    assert [p["pipeline"] for p in rt.publisher.payloads] == ["front_tags", "fuel"]


def test_brio_profile_reports_paired_samples_without_network_or_preview(monkeypatch):
    from custom_vision import profile_camera

    cfg = load_config("config/jetson-brio.yaml")
    tags, objects = cfg["pipelines"]
    assert tags["camera"] == objects["camera"]
    assert cfg["parallel_pair"] and not cfg["networktables"]["enabled"]
    assert tags["camera"]["controls"] == {"auto_exposure": 3, "exposure_dynamic_framerate": 0}
    assert objects["settings"]["input_size"] == [512, 320]
    assert objects["settings"]["group_fuel"]
    assert tags["settings"]["quad_decimate"] == 2.
    frames = [np.zeros((24, 32, 3), np.uint8)] * 7
    camera = FakeCamera((True, image) for image in frames)
    monkeypatch.setattr(app, "open_camera", lambda _: camera)
    monkeypatch.setattr(app, "make_detector", lambda *_: FakeDetector())
    monkeypatch.setattr(app, "Dashboard", lambda *_a, **_k: pytest.fail("UI should be disabled"))
    code, report = profile_camera.run("config/jetson-brio.yaml", 5, 2)
    assert code == 0 and report["paired_observations"] == 5
    assert all(row["sampled"] == 5 for row in report["cameras"])


def test_slowest_full_window_counts_only_new_packets():
    from custom_vision.profile_camera import slowest_window

    assert slowest_window([0, .8], 1) is None
    assert slowest_window([0, .5, 1, 1.5, 2], 1) == 2
    assert slowest_window([0, .5, .75, 2, 2.5], 1) == 0
    assert slowest_window([0, 1, 3, 6, 7, 11], 10) == .4


def test_processed_fps_window_absorbs_jitter_but_reports_real_slowdown_and_resets():
    state = {}
    for i in range(61):
        rate = app.processed_fps(state, 10. + i / 30 + (i % 2) * .007)
    assert rate == pytest.approx(30., abs=.3)
    for i in range(1, 18):
        rate = app.processed_fps(state, 12. + i / 15)
    assert rate == pytest.approx(15.)
    assert len(state["completion_times"]) <= 17
    state["failed"] = True
    assert app.processed_fps(state, 19.) == 0.


def test_pi_preview_negotiates_only_uncalibrated_grayscale(monkeypatch):
    camera = dict(source=0, backend="v4l2", width=1280, height=800,
                  fps=60, fourcc="MJPG", mjpeg_grayscale=True)
    tag = dict(type="apriltag", camera=camera)
    role = "orange_pi_5_tags"
    group = [(tag, None)]
    preview = app._pi_preview_settings(group, role)
    assert preview["_pi_preview"] and "_pi_preview" not in camera
    assert app._pi_preview_settings(group, None) is camera
    assert app._pi_preview_settings(group * 2, role) is camera
    for key in ("calibration", "calibration_data"):
        assert app._pi_preview_settings([(dict(tag, **{key: "present"}), None)], role) is camera

    class Capture:
        def set(self, *args):
            return True

        def get(self, key):
            return {app.cv2.CAP_PROP_FRAME_WIDTH: 1280, app.cv2.CAP_PROP_FRAME_HEIGHT: 720}[key]

        def isOpened(self):
            return True

    monkeypatch.setattr(app.cv2, "VideoCapture", lambda *args: Capture())
    monkeypatch.setattr(app, "physical_device", lambda *args: None)
    monkeypatch.setattr(app, "LatestFrameCapture", lambda capture: capture)
    assert app.open_camera(preview).shape == (720, 1280)
    assert app.open_camera(camera).shape == (800, 1280)
