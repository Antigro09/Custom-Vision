"""Extra bytes in a complete MJPEG scan are counted. Other corruption is rejected."""
import logging
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
import yaml

from custom_vision.camera import ColorMjpeg
from custom_vision.config import load_config


def test_diagnostics_follow_each_decoded_frame_and_log_once(caplog):
    data = np.zeros((1, 640), np.uint8)
    bgr = np.zeros((24, 32, 3), np.uint8)
    warnings = iter((3, 0, 2))
    cap = SimpleNamespace(read=lambda: (True, data), release=lambda: True)
    reader = ColorMjpeg(cap, 32, 24, lambda *_: (bgr, next(warnings)))
    with caplog.at_level(logging.WARNING):
        assert reader.read()[1] is bgr
        first = reader.capture_stats
        assert reader.read()[0] and reader.read()[0]
    assert first["padding_events"] == 3 and first["frames"] == 1
    assert reader.capture_stats["padded_frames"] == 2 and reader.capture_stats["padding_events"] == 5
    assert caplog.text.count("Extra bytes at JPEG markers") == 1
    cap.read = lambda: (True, bgr)
    assert reader.read()[1] is bgr and reader.capture_stats["decoder"] == "opencv"
    cap.read = lambda: (True, bgr[..., 0])
    assert reader.read() == (False, None)
    cap.read = lambda: (True, data)

    def broken(*args):
        raise ValueError("truncated")
    reader.decode = broken
    assert reader.read() == (False, None) and "truncated" in caplog.text
    assert reader.release()


def test_native_option_requires_single_color_v4l2_jpeg(tmp_path):
    config = yaml.safe_load(Path("config/jetson-brio.yaml").read_text())
    path = tmp_path / "color.yaml"
    config["pipelines"] = config["pipelines"][:1]
    config["parallel_pair"] = False
    cam = config["pipelines"][0]["camera"]
    cam["native_mjpeg"] = True
    path.write_text(yaml.safe_dump(config))
    assert load_config(path)["pipelines"][0]["camera"]["native_mjpeg"]
    for patch in (dict(native_mjpeg=1), dict(backend="auto"), dict(mjpeg_grayscale=True),
                  dict(fourcc="YUYV"), dict(stereo={})):
        config["pipelines"][0]["camera"] = {**cam, **patch}
        path.write_text(yaml.safe_dump(config))
        with pytest.raises(ValueError, match="native_mjpeg"):
            load_config(path)


@pytest.mark.parametrize("w,h", [(53, 41), (1280, 720), (1280, 800)])
def test_system_jpeg_matches_opencv_and_rejects_truncation(w, h):
    fast = pytest.importorskip('custom_vision._mjpeg_decode')
    image = np.random.default_rng(1086).integers(0,256,(h,w,3),dtype=np.uint8)
    ok, raw = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_RST_INTERVAL, 3])
    assert ok
    ref = cv2.imdecode(raw, cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
    bgr, count = fast.decode(raw, w, h)
    assert count == 0 and np.array_equal(ref, bgr)
    pos = raw.tobytes().index(b'\xff\xd0')
    for index in (pos, len(raw)-2):
        # A few bytes can disappear into libjpeg's entropy lookahead.
        padded = np.insert(raw, index, np.ones(32, np.uint8))
        pixels, events = fast.decode(padded, w, h)
        assert events == 1 and np.array_equal(ref, pixels)
    with pytest.raises(ValueError):
        fast.decode(raw, h, w)
    for broken in (raw[1:], raw[:-2], raw[:32], raw[:pos+5], raw[:2]):
        with pytest.raises(ValueError):
            fast.decode(broken, w, h)
    with pytest.raises((TypeError, ValueError)):
        fast.decode(raw[::2], w, h)
    assert np.array_equal(fast.decode(raw, w, h)[0], ref)


def test_one_bad_jpeg_skips_to_the_next_new_image_but_a_persistent_error_reconnects():
    values = iter([1, 0, 2, 0, 0, 3])
    def packet():
        return True, np.full(8, next(values), np.uint8)

    def decode(data, width, height):
        if not data[0]:
            raise ValueError("Premature end of JPEG file")
        return np.full((height, width, 3), data[0], np.uint8), 0

    reader = ColorMjpeg(SimpleNamespace(read=packet), 32, 24, decode)
    assert np.all(reader.read()[1] == 1)
    first = reader.capture_stats
    assert np.all(reader.read()[1] == 2)
    assert reader.capture_stats["rejected_frames"] == 1 and first["rejected_frames"] == 0
    assert reader.capture_stats["frames"] == 2
    assert reader.read() == (False, None)
    assert reader.rejected == 3 and next(values) == 3


def test_failed_device_read_is_not_retried_as_bad_jpeg():
    reads = iter([(False, None)])
    cap = SimpleNamespace(read=lambda: next(reads))
    reader = ColorMjpeg(cap, 32, 24, None)
    assert reader.read() == (False, None)
    assert reader.rejected == 0
