"""Opt-in sibling package required for the experimental recorder only."""

import io
import math
import socket
import sys
import time
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import urlopen

import cv2
import numpy as np
import pytest

sibling = Path(__file__).resolve().parents[2] / "FRC-World-Model"
if (sibling / "frc_world_model/fuel_motion.py").is_file():
    sys.path.insert(0, str(sibling))
pytest.importorskip("frc_world_model.fuel_motion")
from custom_vision.driveway import __main__ as cli
from custom_vision.driveway.demo import demo, project
from custom_vision.driveway.geometry import Plane, Scene, center
from custom_vision.driveway.score import score
from custom_vision.driveway.session import Recorder, html, replay, serve
from custom_vision.driveway.telemetry import TOPIC, Link, PoseIndex, valid


def survey():
    return {
        "format": "fuel-plane-1",
        "device": "cam",
        "size": [1280, 720],
        "points": [[*project(x, y), x, y] for x, y in cli.MARKS],
    }


def hit(x=2, y=0.25):
    u, v = project(x, y)
    return {
        "class_id": 0,
        "label": "fuel",
        "confidence": 0.9,
        "bbox_xyxy": [u - 18, v - 18, u + 18, v + 18],
    }


def sample(i, t, a=0):
    return [i, t + 2000, t, 1, 0, 1, 0, i * 0.02, 2, a, 1.0, 0, 0, 0, 0, 0, 1.0]


def entry(rows=(), epoch=2):
    return {
        "link": "synced",
        "server_us": 142000,
        "epoch": epoch,
        "rows": [{"epoch": epoch, "row": r} for r in rows],
    }


def test_geometry_and_ego_motion():
    plane = Plane(survey(), "cam")
    assert plane.rms < 0.001
    assert not plane.hit(0, hit(4.2))
    assert not center(dict(hit(), ball_count=2))
    assert not center(dict(hit(), label="robot"))
    assert not center(dict(hit(), temporal_recovery=True))
    assert not center(dict(hit(), bbox_xyxy=[0, 10, 20, 30]))
    scene = Scene(plane)
    for i in range(14):
        f = scene.update(
            0.04 * i, [hit(2 - i * 0.03, 0.25)], (0, i * 0.03, math.pi / 2)
        )
    (t,) = f["tracks"]
    assert (t["x"], t["y"], t["vx"], t["vy"]) == pytest.approx(
        (-0.25, 2, 0, 0), abs=0.0001
    )
    assert scene.update(0.58, [hit()], None)["reason"]
    assert scene.update(0.61, [hit()])["tracks"][0]["id"] != t["id"]
    assert Scene(None).update(1, [hit()])["tracks"] == []


def test_survey_rejects_wrong_mode_or_axis_and_bad_check():
    with pytest.raises(ValueError):
        Plane(survey(), "other")
    for field, value in [("size", [640, 360]), ("points", survey()["points"][:8])]:
        with pytest.raises(ValueError):
            Plane({**survey(), field: value}, "cam")
    data = survey()
    data["points"][-1][2] += 0.25
    with pytest.raises(ValueError, match="error"):
        Plane(data, "cam")
    data = survey()
    for mark in data["points"]:
        mark[3] *= -1
    with pytest.raises(ValueError, match="axes"):
        Plane(data, "cam")


def test_survey_needs_stable_samples():
    read = lambda: (None, None, [hit()], 0)
    assert cli.sample(read) == pytest.approx(project(2, 0.25))
    assert cli.sample(lambda: (None, None, [hit(), hit()], 0)) is None
    source = iter([hit()] * 11 + [hit(1.5)])
    assert cli.sample(lambda: (None, None, [next(source)], 0)) is None


def test_epoch_clock_and_wrap():
    a = sample(1, 100000, 3.1)
    b = sample(2, 120000, -3.1)
    event = entry([a, b])
    poses = PoseIndex([{"telemetry": event}])
    assert poses.lookup(event, 32) == pytest.approx((0.03, 2, math.pi))
    for ms in [None, 0, 100]:
        assert poses.lookup(event, ms) is None
    assert poses.lookup(entry(epoch=3), 32) is None
    for i, v in [(0, 3), (3, 2), (4, 1), (5, 0), (6, 1), (16, 0)]:
        bad = b.copy()
        bad[i] = v
        assert PoseIndex([{"telemetry": entry([a, bad])}]).lookup(event, 32) is None
    assert not valid([1] * 16)
    assert Link().read(1)["link"] == "off"


def test_networktables_loopback(tmp_path):
    ntcore = pytest.importorskip("ntcore")
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    server = ntcore.NetworkTableInstance.create()
    client = ntcore.NetworkTableInstance.create()
    server.startServer(str(tmp_path / "test.json"), "127.0.0.1", 0, port)
    client.setServer("127.0.0.1", port)
    client.startClient4("inspector-loopback")
    pub = server.getDoubleArrayTopic(TOPIC).publish()
    link = Link(instance=client)
    try:
        end = time.monotonic() + 4
        i = 0
        while time.monotonic() < end:
            i += 1
            pub.set(sample(i, ntcore._now()))
            server.flush()
            time.sleep(0.02)
            tel = link.read(time.monotonic_ns() // 1000)
            if tel["rows"] and tel["link"] == "synced":
                assert tel["rows"][0]["row"][5:7] == [1, 0]
                break
        else:
            pytest.fail(str(tel))
    finally:
        link.close()
        pub.close()
        client.stopClient()
        server.stopServer()
        for inst in [client, server]:
            ntcore.NetworkTableInstance.destroy(inst)


def test_record_and_replay_http(tmp_path):
    path = tmp_path / "private"
    rec = Recorder(path, "cam", Plane(survey(), "cam"), stationary=True)
    try:
        for i, us in enumerate([100, 40100, 76100, 125100]):
            rec.add(
                np.full((720, 1280, 3), i * 50, np.uint8), us, [hit()], Link().read(us)
            )
        with pytest.raises(RuntimeError, match="Motion"):
            rec.add(
                np.zeros((720, 1280, 3)), 140000, [hit()], entry([sample(1, 120000)])
            )
    finally:
        rec.close()
    data, jpeg = replay(path)
    assert data["frames"][-1]["t"] == 0.125
    assert data["frames"][-1]["tracks"][0]["samples"] == 4
    assert not data["incomplete"]
    assert "test\\u003c/script>" in html({"title": "test</script>"})
    server = serve(data, 0, jpeg, rec)
    url = "http://127.0.0.1:" + str(server.server_port)
    try:
        assert b"World Model Inspector" in urlopen(url).read()
        buf = urlopen(url + "/frame/2").read()
        assert abs(cv2.imdecode(np.frombuffer(buf, np.uint8), 1).mean() - 100) < 2
        for route in ["/frame/4", "/frame/-1", "/../manifest.json"]:
            with pytest.raises(HTTPError):
                urlopen(url + route)
    finally:
        server.shutdown()
        server.server_close()
    with pytest.raises(FileExistsError):
        Recorder(path, "cam")
    (path / "frames.mjpg").write_bytes(b"corrupt")
    with pytest.raises(ValueError, match="Incomplete"):
        replay(path)


def test_disconnect_keeps_partial_pixels_only(tmp_path, monkeypatch):
    rec = Recorder(tmp_path / "broken", "cam")
    im = np.zeros((720, 1280, 3), np.uint8)
    try:
        rec.add(im, 300, [hit()], entry())
        for frame, ts in [(im, 300), (im[:4], 400)]:
            with pytest.raises(ValueError):
                rec.add(frame, ts, [hit()], entry())
    finally:
        rec.close(False)
    data, _ = replay(rec.path)
    assert data["incomplete"] and not data["frames"][0]["tracks"]
    rec = Recorder(tmp_path / "low", "cam")
    monkeypatch.setattr("shutil.disk_usage", lambda path: type("D", (), {"free": 256}))
    rec.add(im, 1, [], entry())
    with pytest.raises(RuntimeError, match="512"):
        rec.close()
    assert not (rec.path / "complete.json").exists()


def test_demo_gap_and_choice_change():
    frames = demo()["frames"]
    assert len(frames) == 161
    assert len(frames[28]["choices"]["0.5"][0]["ids"]) == 3
    assert len(frames[-1]["choices"]["0.5"][0]["ids"]) == 2
    assert sum(t["age"] > 0 for f in frames for t in f["tracks"]) == 6
    assert all(1 not in c["ids"] for c in frames[42]["choices"]["0.5"])
    assert frames[47]["tracks"][0]["id"] == 1


def test_score_matches_only_independent_rows():
    data = demo()
    rows = (
        "frame,forecast_origin_s,ball,track_id,horizon_ms,future_x_m,future_y_m\n"
        "29,1.12,A,1,160,1.95,0\n30,1.16,A,wrong,160,1.96,0\n31,1.2,A,,160,1.97,0\n"
    )
    result = score(data, io.StringIO(rows))["160"]
    assert result["scored"] == result["wrong_id"] == result["missing"] == 1
    with pytest.raises(ValueError, match="Origin"):
        score(data, io.StringIO(rows.replace("1.12", "1.19")))


def test_real_command_path_with_mock_camera(tmp_path, monkeypatch):
    import json
    from contextlib import contextmanager

    pointer = iter(range(200))
    frame = np.zeros((720, 1280, 3), np.uint8)

    @contextmanager
    def camera(device):
        yield lambda: (frame, 1000 + next(pointer) * 40000, [hit()], 0)

    monkeypatch.setattr(cli, "camera", camera)
    monkeypatch.setattr("builtins.input", lambda text: "")
    path = tmp_path / "day"
    plane = tmp_path / "survey.json"
    plane.write_text(json.dumps(survey()))
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "driveway",
            "record",
            "--camera",
            "cam",
            "--out",
            str(path),
            "--series",
            "--stationary",
            "--seconds",
            ".11",
            "--plane",
            str(plane),
        ],
    )
    cli.main()
    assert len(list(path.glob("*-dev/complete.json"))) == 12
    assert len(list(path.glob("*-test/complete.json"))) == 6
    last, _ = replay(path / "18-test")
    assert len(last["frames"]) == 4 and last["frames"][-1]["tracks"]


def test_moving_record_indices_and_missing_pose(tmp_path):
    path = tmp_path / "motion"
    rec = Recorder(path, "cam", Plane(survey(), "cam"), delay_ms=32)
    try:
        for i in range(4):
            row = entry([sample(i + 1, 100000 + 20000 * i)])
            row["server_us"] = 142000 + i * 20000
            rec.add(
                np.zeros((720, 1280, 3), np.uint8),
                1000000 + 20000 * i,
                [hit(2 - 0.02 * i)],
                row,
            )
    finally:
        rec.close()
    data, _ = replay(path)
    assert data["frames"][0]["pose"] == pytest.approx([0.03, 2, 0])
    assert data["frames"][-1]["tracks"] == []
    assert data["frames"][2]["tracks"][0]["x"] == pytest.approx(2.03, abs=0.001)


def test_inspector_browser(tmp_path):
    """Actual JS and CSS, with a synthetic input. No network or existing Chrome profile."""
    import os
    import shutil
    import subprocess

    browser = (
        os.environ.get("INSPECTOR_CHROME")
        or shutil.which("chromium")
        or "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"
    )
    if not Path(browser).is_file():
        pytest.skip("No local Chrome")
    probe = """<script>
    const check=(test,msg)=>{if(!test)throw Error(msg)};
    try {
      check(document.body.scrollWidth<=innerWidth,"horizontal overflow");
      check($("ranks").children[1].textContent.includes("3 balls"),"wrong winner");
      $("jump").click();check($("state").textContent==="PREDICTED ONLY","gap");
      $("horizons").children[0].click();check($("when").textContent==="+160 ms","horizon");
      $("next").click();check(pos===41,"step");
      $("switch").click();check($("ranks").children[1].textContent.includes("2 balls"),"pick change");
      $("ranks").children[2].click();check(track(frames[pos]),"selection");
      $("seek").value=28;$("seek").dispatchEvent(new Event("input"));check(pos===28,"seek");
      $("play").click();check(playing,"play");$("play").click();check(!playing,"pause");
      document.body.textContent="PASS_"+innerWidth;
    }catch(e){document.body.textContent="FAIL_"+e.message}
    </script>"""
    from html import escape

    page = escape(html(demo()).replace("</body>", probe + "</body>"), quote=True)
    outer = tmp_path / "outer.html"
    outer.write_text(f"""<iframe srcdoc="{page}" width="390" height="844"></iframe>
    <iframe srcdoc="{page}" width="1320" height="858"></iframe>
    <script>window.onload=()=>document.body.textContent=Array.from(document.querySelectorAll("iframe")).map(f=>f.contentDocument.body.textContent.trim().slice(0,28)).join("|")</script>""")
    output = subprocess.run(
        [
            browser,
            "--headless",
            "--disable-background-networking",
            "--no-first-run",
            "--user-data-dir=" + str(tmp_path / "chrome"),
            "--dump-dom",
            outer.as_uri(),
        ],
        capture_output=True,
        text=True,
        check=True,
        timeout=25,
    )
    assert "PASS_390|PASS_1320" in output.stdout


def test_capture_path_including_grid_without_hardware(monkeypatch, tmp_path):
    import argparse
    import json

    from custom_vision import app

    calls = []

    class MockCamera:
        dropped_frames = 0
        last_capture_monotonic = 1.0

        def read(self):
            self.last_capture_monotonic += 0.04
            return True, np.zeros((720, 1280, 3), np.uint8)

        def release(self):
            calls.append("released")

    class MockDetector:
        def __init__(self, pipeline, config):
            assert not config["networktables"]["enabled"]
            assert not pipeline["settings"]["group_fuel"]
            assert pipeline["settings"]["cuda_preprocess"]
            assert pipeline["camera"]["source"] == "/dev/v4l/by-id/test-camera"
            self.n = -5

        def process(self, frame, captured):
            i = max(0, self.n // 12)
            self.n += 1
            return [hit(*cli.MARKS[i])]

        def close(self):
            calls.append("closed")

    monkeypatch.setattr(app, "make_detector", MockDetector)
    monkeypatch.setattr(app, "open_camera", lambda cfg: MockCamera())
    monkeypatch.setattr(Path, "is_char_device", lambda self: True)
    monkeypatch.setattr("builtins.input", lambda prompt: "")
    args = argparse.Namespace(
        camera="/dev/v4l/by-id/test-camera", marks=None, out=tmp_path / "plane.json"
    )
    with cli.camera(args.camera) as read:
        cli.grid(args, read)
    assert calls == ["released", "closed"]
    assert Plane(json.loads(args.out.read_text()), args.camera).rms < 0.001


def test_preview_clears_old_frames_on_reconnect(monkeypatch):
    import argparse
    from contextlib import contextmanager
    from types import SimpleNamespace

    observed = []
    stream = SimpleNamespace()
    image = np.zeros((720, 1280, 3), np.uint8)

    def serve(data, port, recorder):
        stream.source = recorder
        return SimpleNamespace(shutdown=lambda: None, server_close=lambda: None)

    @contextmanager
    def camera(path):
        assert stream.source.latest is None

        def read():
            if stream.source.latest is None:
                return image, 1000000 + len(observed) * 200000, [hit()], 0
            observed.append(stream.source.latest[1])
            if len(observed) == 1:
                raise RuntimeError("test gap")
            raise KeyboardInterrupt

        yield read

    monkeypatch.setattr(cli, "camera", camera)
    monkeypatch.setattr(cli, "serve", serve)
    monkeypatch.setattr(time, "sleep", lambda _: None)
    with pytest.raises(KeyboardInterrupt):
        cli.preview(
            argparse.Namespace(camera="/dev/v4l/by-id/test", plane=None, port=0)
        )
    assert [f["t"] for f in observed] == [0.0, 0.2]
    assert all(f["reason"] == "Need calibration" for f in observed)


def test_radial_survey_and_corner_jitter():
    data = survey()
    data.update(format="fuel-plane-2", radial=0.35)
    for pt in data["points"]:
        offset = np.array(pt[:2]) - [640, 360]
        r2 = offset @ offset / 640**2
        pt[:2] = [640, 360] + offset * 2 / (1 + math.sqrt(1 + 1.4 * r2))
    plane = Plane(data, "cam")
    assert plane.rms < 0.001
    u, v, x, y = data["points"][0]
    assert plane.project(u, v) == pytest.approx((x, y), abs=0.001)
    det = hit()
    for shift, accepted in [(1, True), (5, False)]:
        det["bbox_xyxy"] = [u - 10, v + shift - 10, u + 10, v + shift + 10]
        assert (plane.hit(0, det) is not None) == accepted
    with pytest.raises(ValueError):
        Plane(dict(data, radial=1), "cam")


def test_curved_survey_boundary_and_display_reason():
    data = survey()
    data.update(format="fuel-plane-2", radial=0.35)
    for pt in data["points"]:
        offset = np.array(pt[:2]) - [640, 360]
        r2 = offset @ offset / 640**2
        pt[:2] = [640, 360] + offset * 2 / (1 + math.sqrt(1 + 1.4 * r2))
    plane = Plane(data, "cam")
    edge = plane.distort(*project(2.99, 0))
    outside = plane.distort(*project(3.35, 0))
    assert plane.rectify(*edge) == pytest.approx(project(2.99, 0))
    assert plane.contains(edge) and not plane.contains(outside)
    detections = [
        dict(hit(), bbox_xyxy=[u - 10, v - 10, u + 10, v + 10])
        for u, v in (edge, outside)
    ]
    f = Scene(plane).update(0, detections)
    assert len(f["tracks"]) == 1
    assert f["excluded"] == {"1": "Outside survey"}
    assert len(f["survey"]) > len(plane.corners)


def test_replay_counts_unpaired_predictions_and_rejects_changed_inputs():
    from custom_vision.driveway.compare import compare, freeze, reference

    scene = Scene(Plane(survey(), "cam"))
    frames = [
        scene.update(i / 10, [hit(1.4 + i / 10)]) | {"t": i / 10, "origin": True}
        for i in range(14)
    ]
    base = freeze(frames, "A")
    points = [(1.4 + i / 10, 0.25) for i in range(14)]
    with pytest.raises(ValueError, match="identical"):
        compare(frames, "B", base, points)
    base["rows"][3]["before"] = None
    table = compare(frames, "A", base, points)
    assert table[2]["old"] + 1 == table[2]["new"]
    assert table[2]["paired"] == table[2]["old"]
    assert table[2]["means"][0] == table[2]["means"][1]
    assert table[2]["wins"] == 0
    assert reference([0, 0.2], points, 0.1) is None
    assert reference([0, 0.1], [None, points[0]], 0.05) is None
    assert reference([0, 0.1], [(0, 0), (1, 0)], 0.05) is None


def test_comparison_recording_and_yellow_reference(tmp_path):
    import json

    from custom_vision.driveway.compare import (
        compare,
        freeze,
        load_clip,
        write,
        yellow_center,
    )

    plane = Plane(survey(), "cam")
    rec = Recorder(tmp_path / "roll", "cam", plane, stationary=True)
    try:
        for i in range(8):
            x = 1.5 + i / 10
            frame = np.zeros((720, 1280, 3), dtype=np.uint8)
            cv2.circle(frame, tuple(map(round, project(x, 0))), 27, (0, 210, 242), -1)
            rec.add(
                frame, i * 100000, [hit(x, 0)], {"rows": [], "link": "off", "epoch": 0}
            )
    finally:
        rec.close()
    frames, plane, digest = load_clip(rec.path, None)
    frozen = freeze(frames, digest)
    path = tmp_path / "frozen.json"
    write(path, json.dumps(frozen))
    with pytest.raises(FileExistsError):
        write(path, "overwrite")
    _, jpeg = replay(rec.path)
    points = [yellow_center(jpeg(i), plane) for i in range(len(frames))]
    assert points[0] == pytest.approx((1.5, 0), abs=0.02)
    table = compare(frames, digest, frozen, points)
    assert table[2]["paired"] > 0 and table[3]["paired"] == 0
    assert table[2]["means"][0] == table[2]["means"][1]
    with pytest.raises(ValueError, match="Single-ball"):
        freeze([dict(frames[0], tracks=frames[-1]["tracks"] * 2)], digest)


def test_crossing_id_review_requires_repeated_direct_sightings():
    from custom_vision.driveway.crossings import assess, score_side

    assert score_side([1, 1], [1, 1]) == "kept"
    assert score_side([1, 1], [1]) == "weak"
    assert score_side([1, 1], []) == "missing"
    assert score_side([1, 1], [2, 2]) == "changed"

    plane = Plane(survey(), "cam")
    uv = [project(2, 0.4), project(2, -0.4)]
    frames = []
    for offset in (-3, -2, 0, 2, 3):
        ids = [4, 7] if offset < 0 else [7, 8]
        frames.append(
            {
                "offset": offset,
                "detections": [{"center": pt} for pt in uv],
                "tracks": [
                    {"id": key, "index": j, "age": 0, "x": 2, "y": (0.4, -0.4)[j]}
                    for j, key in enumerate(ids)
                ],
            }
        )
    result = assess(frames, [uv] * 5, plane)
    assert result["both"] == result["total"] == 4
    assert result["seen"] == result["n"] == 8
    assert [row["status"] for row in result["lanes"]] == ["changed", "kept"]
    for f in frames[3:]:
        f["tracks"][0].update(index=None, age=0.05)
    result = assess(frames, [uv] * 5, plane)
    assert result["coast"] == 2
    assert result["lanes"][1]["status"] == "missing"


def test_mono_trial_only_sends_direct_surveyed_centers():
    from custom_vision.driveway.mono import binding, packet

    plane = Plane(survey(), "cam")
    tracks = [{"id": 7, "index": 0}, {"id": 9, "index": None}]
    row = packet(plane, 42, 123456, [hit(1.6, 0)], tracks)
    assert row[:4] == [binding(plane), 42, 123456, 7]
    assert row[4:] == pytest.approx([1.6, 0], abs=0.001)
    assert packet(plane, 42, None, [hit()], tracks) == []
    assert packet(plane, 42, 123456, [hit()], []) == []
    assert packet(plane, 42, 123456, [], tracks) == row[:3]
    for d in [
        hit(4),
        dict(hit(), confidence=0.35),
        dict(hit(), predicted=True),
        dict(hit(), temporal_recovery=True),
        dict(hit(), ball_count=2),
        dict(hit(), label="robot"),
    ]:
        assert packet(plane, 42, 123456, [d], tracks) == []


def test_partial_arc_requires_approach_and_counts_once():
    from custom_vision.driveway.contact import Touch, outline

    img = np.zeros((720, 1280, 3), np.uint8)
    cv2.circle(img, (610, 687), 113, (0, 210, 230), -1)
    arc = outline(img)
    assert arc == pytest.approx((610, 687, 113), abs=2)
    t = Touch((610, 687, 113))
    far = (610, 580, 102)
    for i, a in enumerate([arc] * 4 + [far] * 4 + [arc] * 8):
        result = t.update(i * 0.05, a)
        assert result["count"] == int(i >= 10)
    # A genuine release rearms the counter. A single missed frame on
    # approach used to discard the release and lose this second crossing.
    for i, a in enumerate([far] * 8 + [None] + [arc] * 5):
        assert t.update(1 + i * 0.05, a)["count"] == 1 + int(i >= 11)
    cv2.circle(img, (850, 687), 113, (0, 210, 230), -1)
    assert outline(img) is None


def test_touch_reranks_without_removing_observations():
    from custom_vision.driveway.contact import Touch

    scene = Scene(Plane(survey(), "cam"))
    f = None
    for i in range(8):
        f = scene.update(i * 0.05, [hit(1.5, 0), hit(2.5, 0)])
    near, far = f["tracks"]
    near["x"] = 0.55
    assert f["choices"]["0.5"][0]["id"] == near["id"]
    touch = Touch((610, 687, 113))
    for i, arc in enumerate([(610, 580, 100)] * 3 + [(610, 687, 113)] * 3):
        touch.review(0.05 * i, arc, f)
    assert touch.count == 1
    assert len(f["tracks"]) == 2
    assert f["choices"]["0.5"][0]["id"] == far["id"]
    near["id"] += 20
    touch.review(0.35, None, f)
    assert f["choices"]["0.5"][0]["id"] == far["id"]


def test_measured_gap_rearms_without_counting_border_jitter():
    from custom_vision.driveway.contact import Touch

    t = Touch((610, 687, 113))
    for i, y in enumerate([657, 656, 658, 675, 683, 680, 685, 687, 689, 686]):
        state = t.update(i * 0.05, (600, y, 113))
        assert state["count"] == int(i >= 8)


def test_measured_touch_survives_brief_hand_occlusion_and_latches():
    from custom_vision.driveway.contact import Touch

    t = Touch((610, 687, 113))
    away = (596, 657, 114)
    held = (611, 693, 118)
    for i in range(8):
        status = t.update(i / 20, away)
    assert status["armed"]
    for i in range(8, 28):
        assert t.update(i / 20, None)["armed"]
    for i in range(28, 628):
        result = t.update(i / 20, held if i < 36 or i % 11 else None)
        assert result["count"] == int(i >= 30)
    assert result["latched"] and not result["armed"]
    for i, a in enumerate(
        [away] * 4 + [held] * 10 + [(610, 660, 85)] * 30 + [held] * 10
    ):
        assert t.update(32 + i / 20, a)["count"] == 1


def test_loss_timeout_and_restart_require_new_observed_release():
    from custom_vision.driveway.contact import Touch

    t = Touch((610, 687, 113))
    away, held = (596, 657, 114), (611, 693, 118)
    for i, a in enumerate([away] * 6 + [None] * 40 + [held] * 10):
        result = t.update(i / 20, a)
    assert result["count"] == 0 and not result["armed"]
    for i, a in enumerate([away] * 8 + [held] * 10):
        result = t.update(3 + i / 20, a)
    assert result["count"] == 1
    t.ignored.add(1)
    t.reset_camera()
    assert not t.ignored
    for i in range(20):
        assert t.update(i / 20, held)["count"] == 1


def test_mono_competing_anchor_requires_single_measured_yellow_disk():
    from custom_vision.driveway.mono import packet

    # Survey at 1.5 mm per pixel, 100 px across a 15 cm ball.
    data = survey()
    data["points"] = [[640 - y * 660, 650 - x * 180, x, y] for x, y in cli.MARKS]
    plane = Plane(data, "cam")
    fuel = dict(hit(), bbox_xyxy=[590, 330, 690, 430])
    other = dict(fuel, label="robot", class_id=1, confidence=0.28)
    image = np.zeros((720, 1280, 3), np.uint8)
    cv2.circle(image, (640, 380), 50, (0, 200, 245), -1)

    def send(boxes, frame=image):
        tracks = [{"id": 4, "index": boxes.index(fuel)}] if fuel in boxes else []
        return packet(plane, 1, 100, boxes, tracks, frame)

    assert len(send([fuel, other])) == 6
    assert send([other, fuel]) == send([fuel])
    assert not send([fuel, other], None)
    assert not send([fuel, other], np.zeros_like(image))
    square = np.zeros_like(image)
    square[330:430, 590:690] = (0, 200, 245)
    assert not send([fuel, other], square)
    assert not send([fuel, other, dict(other)])
    for change in [
        dict(confidence=0.35),
        dict(temporal_recovery=True),
        dict(predicted=True),
        dict(bbox_xyxy=[598, 330, 698, 430]),
        dict(bbox_xyxy=[420, 280, 800, 585]),
        dict(bbox_xyxy=[730, 330, 830, 430]),
        dict(confidence=float("nan")),
    ]:
        assert not send([fuel, dict(other, **change)])
    from custom_vision.driveway.mono import BallEvidence

    jitter = dict(other, bbox_xyxy=[598, 330, 698, 430])
    history = BallEvidence()
    def check(t, box, img=image, who=4):
        return packet(plane, 1, t, [fuel, box], [{"id": who, "index": 0}], img, history)
    assert [bool(check(t, jitter)) for t in (1, 50001, 100001, 150001)] == [
        False, False, False, True
    ]
    assert check(250001, jitter)
    assert not check(300001, jitter, who=5)
    for t in range(350001, 500002, 50000):
        assert check(t, other)
    assert not check(550001, jitter, square)
    weak = dict(other, confidence=0.499)
    assert [bool(check(t, weak)) for t in (600001, 650001, 700001, 750001)] == [
        False, False, False, True
    ]
    assert not check(800001, dict(other, confidence=0.50))
    assert not check(850001, dict(weak, bbox_xyxy=[730, 330, 830, 430]))
    fuel["confidence"] = 0.65
    assert not send([fuel, other])

    evidence = BallEvidence()

    def repeat(t, img=image, who=4):
        return packet(
            plane, 1, t, [fuel, other], [{"id": who, "index": 0}], img, evidence
        )

    assert [bool(repeat(t)) for t in (1, 50001, 100001, 150001)] == [
        False,
        False,
        False,
        True,
    ]
    assert not repeat(200001, square)
    assert not repeat(250001)
    assert not repeat(300001)
    assert not repeat(350001)
    assert not repeat(400001, who=5)
    assert not repeat(600001)


def test_mono_uncertainty_does_not_drop_a_stable_approach_at_185cm():
    from types import SimpleNamespace
    from custom_vision.driveway.mono import packet, uncertainty_limit

    plane = Plane(survey(), "cam")
    tracks = [{"id": 4, "index": 0}]
    obs = SimpleNamespace(x=1.847, y=-0.283, sigma=0.06089)
    plane.hit = lambda i, d: obs
    for x in (1.94, 1.851, 1.850, 1.849, 1.847, 1.846, 1.8):
        obs.x = x
        assert len(packet(plane, 42, 123456, [hit()], tracks)) == 6
    for x, sigma in (
        (0.95, 0.0601),
        (1.35, 0.0601),
        (1.60, 0.076),
        (1.85, 0.091),
        (2.5, 0.091),
        (1.847, float("nan")),
    ):
        obs.x, obs.sigma = x, sigma
        assert not packet(plane, 42, 123456, [hit()], tracks)
    for cm in range(50, 300):
        delta = uncertainty_limit((cm + 1) / 100) - uncertainty_limit(cm / 100)
        assert 0 <= delta <= 0.000601
