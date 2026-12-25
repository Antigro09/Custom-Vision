import json
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "FRC-World-Model"))
pytest.importorskip("frc_world_model.fuel_motion")
from custom_vision.driveway import teleop
from custom_vision.driveway.session import replay


@pytest.mark.parametrize("control", [0, 32, 35, 37, 40, 41, 49, -1])
def test_no_disabled_auto_test_estop_fms_or_detached(control):
    assert (
        teleop.active_run([1, 250000, 100000, 0, 0, 0, 0, 0], 230000, control) is None
    )


def test_recording_clock():
    s = [1, 250000, 200000, 1, 0.1, 0, 0.06, 0]
    assert teleop.active_run(s, 230000, 33) == 200000
    for stamp in [None, 199999, 370001]:
        assert teleop.active_run(s, stamp, 33) is None
    for bad in [[], s[:-1], [1, 250000, 0, *s[3:]], [*s[:-1], float("nan")]]:
        assert teleop.active_run(bad, 230000, 33) is None


def test_two_enables_have_separate_replayable_clips(tmp_path):
    w = teleop.ClipWriter(tmp_path, "camera", None)
    for run in [123, 456]:
        for i in range(2):
            frame = np.full((720, 1280, 3), i * 110, np.uint8)
            w.offer(
                run,
                (
                    frame,
                    run + i,
                    [],
                    dict(link="synced", server_us=run + i, epoch=1, rows=[]),
                ),
            )
        w.offer(None)
    w.close()
    assert not w.failed
    paths = sorted(tmp_path.iterdir())
    assert len(paths) == 2
    for p in paths:
        info, read = replay(p)
        assert not info["incomplete"] and len(info["frames"]) == 2
        assert cv2.imdecode(
            np.frombuffer(read(1), np.uint8), 1
        ).mean() == pytest.approx(110, abs=1)
        assert json.loads((p / "frames.jsonl").read_text().splitlines()[0])[
            "telemetry"
        ]["server_us"] in (123, 456)


def test_low_disk_does_not_finalize(tmp_path, monkeypatch):
    from custom_vision.driveway import session

    monkeypatch.setattr(
        session.shutil, "disk_usage", lambda _: type("Disk", (), {"free": 1})
    )
    w = teleop.ClipWriter(tmp_path, "camera", None)
    w.offer(123, (np.zeros((720, 1280, 3), np.uint8), 200, [], {}))
    w.offer(None)
    w.close()
    assert not list(tmp_path.glob("*/complete.json"))
    assert 123 in w.failed and "failed" in w.status


@pytest.mark.parametrize("disconnect", [False, True])
def test_real_nt_teleop_then_disable_or_disconnect(tmp_path, disconnect):
    import socket
    import time

    nt = pytest.importorskip("ntcore")
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    server, client = (nt.NetworkTableInstance.create() for _ in range(2))
    server.startServer(str(tmp_path / "nt.json"), "127.0.0.1", 0, port)
    client.setServer("127.0.0.1", port)
    client.startClient4("teleop-replay")
    control = server.getIntegerTopic("/FMSInfo/FMSControlData").publish()
    heartbeat = server.getDoubleArrayTopic(teleop.TOPIC).publish()
    drive = server.getDoubleArrayTopic("/WorldModel/DriveV1").publish()
    folder = tmp_path / "video"
    recorder = teleop.TeleopRecorder(client, folder, "mock", None)
    image = np.zeros((720, 1280, 3), dtype=np.uint8)
    index = 0

    def tick(word, run):
        nonlocal index
        index += 1
        now = nt._now()
        control.set(word)
        heartbeat.set([1, now, run, 1, 0.1, 0, 0.05, 0.3])
        drive.set(
            [index, now, now - 3000, 1, 0, 1, 0, 0, 0, 0, 0.1, 0, 0, 0.1, 0, 0.05, 1]
        )
        server.flush()
        time.sleep(0.035)
        recorder.sample(
            image,
            time.monotonic_ns() // 1000,
            [],
            [],
            0,
            123,
            "Mono observations",
            [100, 123, now, 1, 1.3, 0.02],
        )

    try:
        for _ in range(12):
            tick(32, 0)
        assert not folder.exists()
        run = nt._now()
        for _ in range(80):
            tick(33, run)
            if recorder.writer.status.startswith("recording ") and recorder.run == run:
                break
        assert recorder.run == run
        for _ in range(8):
            tick(33, run)
        if disconnect:
            client.stopClient()
            for _ in range(10):
                tick(33, run)
            assert recorder.writer.status == "incomplete"
        else:
            for _ in range(10):
                tick(32, 0)
            assert recorder.writer.status.startswith("saved ")
        [clip] = folder.iterdir()
        rows = [
            json.loads(line)["telemetry"]
            for line in (clip / "frames.jsonl").read_text().splitlines()
        ]
        assert len(rows) >= 8 and any(row["rows"] for row in rows)
        for row in rows:
            assert row["camera_boot"] == 123 and row["recording"][2] == run
            assert row["mono_packet"][3:] == [1, 1.3, 0.02]
            assert row["server_us"] >= run and row["control_word"] == 33
        info, _ = replay(clip)
        assert info["incomplete"] == disconnect
        assert info["frames"][0]["recording"][3:7] == [1, 0.1, 0, 0.05]
        assert info["frames"][0]["practice"] == "Mono observations"
    finally:
        recorder.close()
        for pub in (control, heartbeat, drive):
            pub.close()
        client.stopClient()
        server.stopServer()
        for instance in (client, server):
            nt.NetworkTableInstance.destroy(instance)
