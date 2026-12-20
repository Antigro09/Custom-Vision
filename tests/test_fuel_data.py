"""The same paired capture and review contract used with the Jetson."""
from types import SimpleNamespace
import json

import numpy as np
import pytest
import yaml

from custom_vision import app, fuel_data


@pytest.fixture
def sessions(tmp_path, monkeypatch):
    root = tmp_path / "raw"
    rng = np.random.default_rng(1086)

    class FakeCamera:
        last_capture_monotonic = 1.
        released = False

        def read(self):
            self.last_capture_monotonic += .1
            return True, rng.integers(0, 256, (600, 1600, 3), dtype=np.uint8)

        def release(self):
            self.released = True

    monkeypatch.setattr(fuel_data.time, "sleep", lambda _: None)
    for i, part in enumerate(("train","val","test")):
        handle = FakeCamera()
        monkeypatch.setattr(app, "open_camera", lambda cfg: handle)
        args = SimpleNamespace(config="config/jetson-track.yaml", session=part, root=root,
                               scenario="moving", group=f"day{i}", split=part, count=2, interval=.2)
        fuel_data.capture(args)
        assert handle.released
        labels = root/part/"labels"
        assert list(labels.iterdir()) == []
        (labels/"000000.txt").write_text("0 0.3 0.45 0.2 0.1\n")
        (labels/"000001.txt").write_text("")
    return root


def test_grouped_splits_and_explicit_negatives(sessions, tmp_path):
    args = SimpleNamespace(root=sessions, output=tmp_path/"labeled")
    fuel_data.prepare(args)
    assert (args.output/"labels/test/test-000001.txt").read_text() == ""
    assert yaml.safe_load((args.output/"fuel.yaml").read_text())["names"] == {0: "fuel"}
    assert len((args.output/"val.txt").read_text().splitlines()) == 2
    assert len(json.loads((args.output/"audit.json").read_text())) == 6
    missing = sessions/"train/labels/000001.txt"
    missing.unlink()
    with pytest.raises(ValueError, match="Missing review"):
        fuel_data.audit(sessions)


def test_group_leak_and_pair_corruption(sessions):
    path = sessions/"train/session.json"
    old = path.read_text()
    path.write_text(old.replace("day0","day1"))
    with pytest.raises(ValueError, match="crosses splits"):
        fuel_data.audit(sessions)
    path.write_text(old)
    (sessions/"train/right/000000.jpg").write_bytes(b"wrong")
    with pytest.raises(ValueError, match="Corrupt right"):
        fuel_data.audit(sessions)


def test_exact_duplicate_across_days(sessions):
    train = sessions/"train"
    val = sessions/"val"
    data = (train/"left/000000.jpg").read_bytes()
    (val/"left/000000.jpg").write_bytes(data)
    index = val/"frames.jsonl"
    lines = index.read_text().splitlines()
    row = json.loads(lines[0])
    row["sha256"]["left"] = fuel_data.digest(data)
    index.write_text(json.dumps(row)+"\n"+lines[1]+"\n")
    with pytest.raises(ValueError, match="Duplicate image"):
        fuel_data.audit(sessions)


@pytest.mark.parametrize("text", ("1 .5 .5 .1 .1","0 nan .5 .2 .2","0 .9 .5 .3 .1",
                                  "0 .4 .4 0 .1","0 .5 .5 .3 .2\n0 .5 .5 .3 .2"))
def test_invalid_box(text):
    with pytest.raises(ValueError):
        fuel_data.labels(text)


def test_profile_runs_both_eyes_locally(monkeypatch):
    from custom_vision import profile_camera
    import cv2
    frame = np.zeros((600, 1600, 3), np.uint8)
    cv2.circle(frame, (330, 300), 35, (0, 220, 250), -1)
    class Camera:
        dropped_frames = 0
        def read(self):
            self.dropped_frames += 1
            self.last_capture_monotonic = app.time.monotonic()
            return True, frame

        def release(self):
            return True

    monkeypatch.setattr(app, "open_camera", lambda _: Camera())
    original = app.Publisher
    def local(cfg, **kwargs):
        assert not cfg["enabled"]
        return original(cfg, **kwargs)
    monkeypatch.setattr(app, "Publisher", local)
    monkeypatch.setattr(app, "Dashboard", lambda *_a, **_kw: pytest.fail("preview must be disabled"))
    code, info = profile_camera.run("config/jetson-track.yaml", 4, 2)
    assert code == 0 and info["sampled"] == info["with_detections"] == 4
    assert info["dropped_between_samples"] == 3 and info["delivered_fps"] > 0
    assert info["depth_guard"] == {} and info["timing"]["latency_ms"]["p95"] > 0
