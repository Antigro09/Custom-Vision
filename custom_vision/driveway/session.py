"""One private clip per directory. Each indexed JPEG is paired with its own observations."""

import base64
import json
import math
import os
import queue
import shutil
import time
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Thread

import cv2

from .geometry import SIZE, Plane, Scene
from .telemetry import PoseIndex


def encode(value):
    return json.dumps(value, allow_nan=False, separators=(",", ":"))


def frame_data(row, start, scene, poses, meta):
    t = (row["us"] - start) / 1e6
    tel = row["telemetry"]
    pose = (
        (0.0, 0.0, 0.0) if meta["stationary"] else poses.lookup(tel, meta["delay_ms"])
    )
    result = scene.update(t, row["detections"], pose, tel["epoch"])
    if "recording" in tel:
        result.update(
            recording=tel["recording"],
            decision=tel.get("decision_preview", ""),
            practice=tel.get("practice", ""),
        )
    return dict(t=t, detections=row["detections"], link=tel["link"], **result)


class Recorder:
    """Single producer, bounded I/O worker. Stop an overloaded run rather than quietly dropping data."""

    def __init__(
        self,
        path,
        device,
        plane=None,
        stationary=False,
        delay_ms=None,
        drag=0.65,
        source="V8 webcam",
        preview=True,
        reserve_mib=512,
    ):
        self.reserve_mib = reserve_mib
        self.preview = preview
        self.path = Path(path)
        self.scene = Scene(plane, drag)
        self.meta = {
            "format": "driveway-1",
            "size": SIZE,
            "device": device,
            "source": source,
            "start_utc": datetime.now(timezone.utc).isoformat(),
            "stationary": stationary,
            "plane": plane.data if plane else None,
            "delay_ms": delay_ms,
            "drag": drag,
        }
        self.path.mkdir(mode=0o700, parents=True, exist_ok=False)
        (self.path / "manifest.json").write_text(encode(self.meta))
        self.last = None
        self.error = None
        self.count = 0
        self.latest = None
        self.jobs = queue.Queue(8)
        self.worker = Thread(target=self.write)
        self.worker.start()

    def add(self, frame, us, detections, telemetry):
        if self.error:
            raise RuntimeError("Recorder stopped") from self.error
        if (
            frame.shape != (SIZE[1], SIZE[0], 3)
            or type(us) != int
            or (self.last is not None and us <= self.last)
        ):
            raise ValueError("Camera mode or capture clock changed")
        if self.meta["stationary"] and any(
            math.hypot(*e["row"][10:12]) > 0.05 or abs(e["row"][12]) > 0.1
            for e in telemetry["rows"]
        ):
            raise RuntimeError("Motion detected in a stationary clip")
        if self.last is None:
            self.start = us
        self.last = us
        row = {"us": us, "detections": detections, "telemetry": telemetry}
        try:
            self.jobs.put_nowait((frame, row))
        except queue.Full:
            raise RuntimeError(
                "Recorder backlog. Clip incomplete, check storage speed."
            ) from None

    def write(self):
        try:
            with (
                (self.path / "frames.mjpg").open("xb") as pixels,
                (self.path / "frames.jsonl").open("x") as index,
            ):
                while True:
                    job = self.jobs.get()
                    if job is None:
                        if not self.preview:
                            os.fsync(pixels.fileno())
                            os.fsync(index.fileno())
                        return
                    frame, row = job
                    if (
                        self.count % 25 == 0
                        and shutil.disk_usage(self.path).free < self.reserve_mib * 1024**2
                    ):
                        raise RuntimeError(f"Less than {self.reserve_mib} MiB free")
                    ok, jpg = cv2.imencode(
                        ".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 90]
                    )
                    if not ok:
                        raise RuntimeError("JPEG encode failed")
                    row.update(
                        frame=self.count, offset=pixels.tell(), length=jpg.nbytes
                    )
                    data = encode(row)
                    pixels.write(jpg)
                    pixels.flush()
                    index.write(data + "\n")
                    index.flush()
                    self.count += 1
                    if not self.preview:
                        if self.count % 40 == 0:
                            os.fsync(pixels.fileno())
                            os.fsync(index.fileno())
                        continue
                    # Motion-compensated estimates need the following pose and run on replay.
                    info = frame_data(
                        row, self.start, self.scene, PoseIndex([]), self.meta
                    )
                    self.latest = (time.monotonic(), info, jpg)
        except Exception as exc:  # noqa: BLE001 - re-raised by the producer or close()
            self.error = exc

    def close(self, complete=True):
        while self.worker.is_alive():
            try:
                self.jobs.put(None, timeout=0.1)
                break
            except queue.Full:
                continue
        self.worker.join()
        if self.error:
            raise RuntimeError(str(self.error)) from self.error
        if complete and self.count:
            (self.path / "complete.json").write_text(encode({"frames": self.count}))


def replay(path):
    path = Path(path)
    meta = json.loads((path / "manifest.json").read_text())
    if meta["format"] != "driveway-1" or tuple(meta["size"]) != SIZE:
        raise ValueError("Unknown clip format")
    plane = Plane(meta["plane"], meta["device"]) if meta["plane"] else None
    scene = Scene(plane, meta["drag"])
    rows = [
        json.loads(line) for line in (path / "frames.jsonl").read_text().splitlines()
    ]
    if not rows:
        raise ValueError("Empty clip")
    poses = PoseIndex(rows)
    frames = []
    offsets = []
    size = (path / "frames.mjpg").stat().st_size
    end = 0
    for i, row in enumerate(rows):
        if (
            row["frame"] != i
            or row["offset"] != end
            or not 0 < row["length"] <= 5_000_000
            or (i and row["us"] <= rows[i - 1]["us"])
        ):
            raise ValueError("Damaged frame index")
        end += row["length"]
        offsets.append((row["offset"], row["length"]))
        frames.append(frame_data(row, rows[0]["us"], scene, poses, meta))
    complete = path / "complete.json"
    if end > size or (
        complete.exists()
        and (end != size or json.loads(complete.read_text())["frames"] != len(rows))
    ):
        raise ValueError("Incomplete frame data")

    def jpeg(i):
        with (path / "frames.mjpg").open("rb") as file:
            pos, length = offsets[i]
            file.seek(pos)
            return file.read(length)

    return {
        "title": path.name,
        "source": meta["source"],
        "frames": frames,
        "mode": "Stationary" if meta["stationary"] else "Pose sync",
        "incomplete": not complete.exists(),
    }, jpeg


def html(data):
    template = Path(__file__).with_name("inspector.html").read_text()
    return template.replace("/*CLIP*/ null", encode(data).replace("<", r"\u003c"))


def serve(data, port, jpeg=None, recorder=None):
    page = html(data).encode()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            if self.headers.get("Host", "").split(":")[0] not in (
                "localhost",
                "127.0.0.1",
            ):
                return self.send_error(403)
            if self.path == "/":
                body, mime = page, "text/html; charset=utf-8"
            elif self.path == "/live" and recorder:
                latest = recorder.latest
                result = None
                if latest and time.monotonic() - latest[0] < 0.6:
                    result = dict(**latest[1], jpg=base64.b64encode(latest[2]).decode())
                body, mime = encode(result).encode(), "application/json"
            elif (
                jpeg
                and self.path.startswith("/frame/")
                and self.path[7:].isdecimal()
                and len(self.path) < 16
                and int(self.path[7:]) < len(data["frames"])
            ):
                body, mime = jpeg(int(self.path[7:])), "image/jpeg"
            else:
                return self.send_error(404)
            self.send_response(200)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    Thread(target=server.serve_forever, daemon=True).start()
    print(f"Inspector at http://127.0.0.1:{server.server_port}/", flush=True)
    return server
