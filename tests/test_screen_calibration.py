import cv2 as cv
import numpy as np
import pytest

from scripts.screen_calibration import capture, distance, fit


def clean():
    board = np.zeros((54, 3), np.float32)
    board[:, :2] = np.mgrid[:9, :6].T.reshape(-1, 2)
    board[:, :2] -= (4, 2.5)
    k = np.array([[960., 0, 640], [0, 955., 360], [0, 0, 1.]])
    views = []
    for i in range(30):
        r = np.array([.32 * np.sin(i), .45 * np.cos(i * 2.3), .05 * np.cos(i)])
        t = np.array([2.6 * (i % 3 - 1), 1.7 * (i // 3 % 3 - 1), 15.5 + i % 4])
        q = cv.projectPoints(board, r, t, k, np.zeros(5))[0]
        views.append(dict(points=q.reshape(54, 2).tolist()))
    return k, views


def test_held_out_fits_are_intrinsics_only():
    expected, views = clean()
    result = fit(views, (1280, 720))
    assert result["cv_p95_view_rms_px"] < .01
    assert result["views"] == len(views)
    np.testing.assert_allclose(result["camera_matrix"], expected, atol=.01)
    assert "robot_to_camera" not in result


def test_duplicate_and_invalid_views():
    _, views = clean()
    a = np.array(views[0]["points"])
    assert distance(a, a[::-1]) == 0
    for bad in (views[:8], [views[0]] * 26, views[:-1] + [{"points": [[np.nan, 5]] * 54}]):
        with pytest.raises(ValueError):
            fit(bad, (1280, 720))


def test_release_on_wrong_camera_mode(monkeypatch):
    class Source:
        closed = False
        def read(self):
            return True, np.zeros((480, 640), np.uint8)
        def release(self):
            self.closed = True
    source = Source()
    monkeypatch.setattr("custom_vision.app.open_camera", lambda camera: source)
    with pytest.raises(ValueError, match="mode changed"):
        capture(dict(width=1280, height=720), 25, 10, None)
    assert source.closed


def test_offline_tag_board_matches_opencv_dictionary():
    import json
    from pathlib import Path

    board = Path(__file__).resolve().parents[1] / "tools" / "tag-board.html"
    html = board.read_text(encoding="utf-8")
    codes, _ = json.JSONDecoder().raw_decode(html.split("const codes = ", 1)[1])
    assert {int(k) for k in codes} == {*range(3, 9), *range(16, 22)}
    family = cv.aruco.getPredefinedDictionary(cv.aruco.DICT_APRILTAG_36h11)
    for key, code in codes.items():
        bits = np.unpackbits(np.frombuffer(bytes.fromhex(code), dtype=np.uint8))
        marker = cv.aruco.generateImageMarker(family, int(key), 8)
        np.testing.assert_array_equal(bits.reshape(8, 8) * 255, marker)
