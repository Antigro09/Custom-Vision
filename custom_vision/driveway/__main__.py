"""Offline demo, optional stationary camera survey, private recording and replay."""

import argparse
import json
from contextlib import contextmanager
from pathlib import Path
from threading import Event

import numpy as np

from .geometry import SIZE, Plane, center
from .session import Recorder, html, replay, serve
from .telemetry import Link

MARKS = [
    (1, 0.60),
    (1, -0.60),
    (2, 0.95),
    (2, -0.95),
    (3, 0.95),
    (3, -0.95),
    (1.35, 0),
    (2.25, 0.45),
    (2.65, -0.45),
]


@contextmanager
def camera(device):
    from custom_vision.app import make_detector, open_camera
    from custom_vision.config import load_config

    if not device.startswith("/dev/v4l/by-id/") or not Path(device).is_char_device():
        raise ValueError("Select an attached /dev/v4l/by-id/…-video-index0")
    # The optional bundle supplies its own profile. Resolve the engine
    # in the existing Jetson installation, never from the transfer archive.
    cfg = load_config(Path(__file__).resolve().parents[2] / "config/v8-brio-bench.yaml")
    pipe = cfg["pipelines"][0]
    pipe["camera"]["source"] = device
    pipe["settings"]["group_fuel"] = False
    pipe["settings"]["model_path"] = str(Path("models/engine/v8-fp16.engine").resolve())
    detector = make_detector(pipe, cfg)
    try:
        cap = open_camera(pipe["camera"])
        try:

            def read():
                ok, frame = cap.read()
                if not ok or frame is None or frame.shape != (720, 1280, 3):
                    raise RuntimeError("Camera disconnected or changed resolution")
                t = cap.last_capture_monotonic
                detections = detector.process(frame, captured=t)
                read.uncertain = getattr(detector, "unconfirmed_robots", [])
                return (
                    frame,
                    round(t * 1e6),
                    detections,
                    cap.dropped_frames,
                )

            for _ in range(5):
                read()
            yield read
        finally:
            cap.release()
    finally:
        detector.close()


def sample(read):
    points = []
    for _ in range(12):
        _, _, dets, _ = read()
        hits = [center(d) for d in dets if d["label"] == "fuel"]
        if len(hits) != 1 or hits[0] is None:
            return None
        points.append(hits[0])
    uv = np.median(points, axis=0)
    if np.linalg.norm(points - uv, axis=1).max() > 5:
        return None
    return uv.tolist()


def grid(args, read):
    marks = json.loads(args.marks.read_text()) if args.marks else MARKS
    points = []
    for i, (x, y) in enumerate(marks):
        while True:
            input(
                f"{i + 1}/{len(marks)}   Forward {x:.2f} m, left {y:+.2f} m. Place one ball, step clear, then Enter. "
            )
            uv = sample(read)
            if uv is not None:
                points.append([*uv, x, y])
                break
            print(
                "Need one stable, fully visible FUEL for 12 frames. Try the same mark again."
            )
    data = {
        "format": "fuel-plane-1",
        "device": args.camera,
        "size": SIZE,
        "points": points,
    }
    plane = Plane(data, args.camera)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("x") as file:
        json.dump(data, file, indent=2)
    print(
        f"Check RMS {100 * plane.rms:.1f} cm, max {100 * max(plane.check_errors):.1f} cm"
    )


def record(args, read):
    plane = (
        Plane(json.loads(args.plane.read_text()), args.camera) if args.plane else None
    )
    link = Link(args.team)
    try:
        rec = Recorder(
            args.out, args.camera, plane, args.stationary, args.delay_ms, args.drag
        )
        server = None
        complete = False
        try:
            if args.port:
                server = serve(
                    {
                        "title": args.out.name,
                        "source": "V8 webcam",
                        "mode": "Stationary" if args.stationary else "Raw capture",
                        "live": True,
                        "frames": [],
                    },
                    args.port,
                    recorder=rec,
                )
            print("Recording", args.out, flush=True)
            start = None
            while True:
                frame, us, dets, dropped = read()
                if start is None:
                    start = us
                telemetry = link.read(us)
                telemetry["camera_skips_total"] = dropped
                rec.add(frame, us, dets, telemetry)
                if us - start >= args.seconds * 1e6:
                    complete = True
                    break
        finally:
            if server:
                server.shutdown()
                server.server_close()
            rec.close(complete)
            print(rec.count, "frames indexed")
    finally:
        link.close()


def preview(args):
    """Live preview. Only a configured practice service may record Teleop."""
    from types import SimpleNamespace

    import cv2

    from .geometry import Scene

    plane = (
        Plane(json.loads(args.plane.read_text()), args.camera) if args.plane else None
    )
    import time

    stream = SimpleNamespace(latest=None)
    touch = None
    if getattr(args, "touch_arc", None):
        from .contact import Touch, outline

        touch = Touch(args.touch_arc)
    sender = None
    if getattr(args, "mono_practice", False):
        from .mono import Sender

        if plane is None:
            raise ValueError("Practice observations need a surveyed plane")
        sender = Sender(plane)
    if not args.camera.startswith("/dev/v4l/by-id/"):
        raise ValueError("Use a stable USB camera path")
    server = serve(
        {
            "title": "Practice · robot relative" if sender else "Live webcam",
            "source": "V8 live",
            "mode": "Robot relative" if sender else "Stationary",
            "live": True,
            "frames": [],
        },
        args.port,
        recorder=stream,
    )
    video = None
    video_error = None
    try:
        if getattr(args, "teleop_dir", None):
            from .teleop import TeleopRecorder
            if sender is None:
                raise ValueError("--teleop-dir requires --mono-practice")
            try:
                video = TeleopRecorder(sender.nt, args.teleop_dir, args.camera, plane)
            except Exception as exc:
                video_error = "unavailable"
                print("Teleop video unavailable:", exc, flush=True)
        start = None
        for attempt in range(20):
            try:
                with camera(args.camera) as read:
                    scene = Scene(plane)
                    if touch:
                        touch.reset_camera()
                    last = -1.0
                    while True:
                        frame, us, dets, dropped = read()
                        if start is None:
                            start = us
                        t = (us - start) / 1e6
                        estimate = scene.update(t, dets)
                        link = (
                            sender.send(us, dets + read.uncertain, estimate["tracks"], frame)
                            if sender
                            else "off"
                        )
                        if video:
                            try:
                                video.sample(frame, us, dets, read.uncertain, dropped,
                                             sender.boot, link, sender.last_packet)
                                estimate["video"] = video.writer.status
                            except Exception as exc:
                                estimate["video"] = "unavailable"
                                print("Video unavailable:", exc, flush=True)
                        elif video_error:
                            estimate["video"] = video_error
                        if touch:
                            estimate["touch"] = touch.review(
                                t, outline(frame), estimate
                            )
                        if t - last < 0.09:
                            continue
                        ok, jpg = cv2.imencode(
                            ".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 78]
                        )
                        if not ok:
                            raise RuntimeError("Preview encoding failed")
                        stream.latest = (
                            us / 1e6,
                            dict(t=t, detections=dets, link=link, **estimate),
                            jpg,
                        )
                        last = t
            except (RuntimeError, ValueError, cv2.error) as exc:
                stream.latest = None
                if sender:
                    raise
                print(f"Preview unavailable: {exc}", flush=True)
                if attempt == 19:
                    raise
                time.sleep(2)
    finally:
        if video:
            video.close()
        if sender:
            sender.close()
        server.shutdown()
        server.server_close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="cmd", required=True)
    live = commands.add_parser(
        "preview", help="Live view with optional Teleop capture"
    )
    live.add_argument(
        "--mono-practice",
        action="store_true",
        help="Send observed ball centers to team 1086 for a supervised practice trial",
    )
    live.add_argument(
        "--touch-arc",
        type=float,
        nargs=3,
        metavar=("U", "V", "R"),
        help="Read-only optical contact reference in pixels for this camera",
    )
    live.add_argument("--camera", required=True)
    live.add_argument("--plane", type=Path)
    live.add_argument("--teleop-dir", type=Path)
    live.add_argument("--port", type=int, default=16816)
    labels = commands.add_parser("score")
    labels.add_argument("path", type=Path)
    labels.add_argument("csv", type=Path)
    for name in ("demo", "replay", "grid", "record"):
        p = commands.add_parser(name)
        if name != "grid":
            p.add_argument(
                "--port",
                type=int,
                default=0 if name == "record" else 16806,
                help="Loopback only. 0 disables.",
            )
        if name == "demo":
            p.add_argument("--html", type=Path)
        if name == "replay":
            p.add_argument("path", type=Path)
        if name in ("grid", "record"):
            p.add_argument("--camera", required=True)
            p.add_argument("--out", type=Path, required=True)
        if name == "grid":
            p.add_argument("--marks", type=Path)
        if name == "record":
            p.add_argument(
                "--series",
                action="store_true",
                help="Prompt through 18 stationary clips",
            )
            p.add_argument("--team", type=int)
            p.add_argument("--plane", type=Path)
            p.add_argument("--delay-ms", type=float)
            p.add_argument("--seconds", type=float, default=10.0)
            p.add_argument("--drag", type=float, default=0.65)
            mode = p.add_mutually_exclusive_group(required=True)
            mode.add_argument("--stationary", action="store_true")
            mode.add_argument("--moving", action="store_true")
    args = parser.parse_args()
    if args.cmd == "preview":
        preview(args)
        return
    if args.cmd == "score":
        from .score import score

        data, _ = replay(args.path)
        with args.csv.open(newline="") as labels:
            print(json.dumps(score(data, labels), indent=2))
        return
    if args.cmd in ("demo", "replay"):
        if args.cmd == "demo":
            from .demo import demo

            data, jpeg = demo(), None
            if args.html:
                args.html.write_text(html(data))
        else:
            data, jpeg = replay(args.path)
        print(
            len(data["frames"]),
            "frames,",
            sum(bool(f["tracks"]) for f in data["frames"]),
            "with tracks",
        )
        if args.port:
            server = serve(data, args.port, jpeg)
            try:
                Event().wait()
            finally:
                server.shutdown()
                server.server_close()
        return
    if args.out.exists():
        parser.error("Use a new output path for each run")
    if args.cmd == "record":
        if not 0 < args.seconds <= 600 or not 0 <= args.drag <= 3:
            parser.error("Set duration in (0, 600] seconds and drag in [0, 3]")
        if args.moving and not args.team:
            parser.error("Moving clips require --team for pose logging")
        if args.delay_ms is not None and (
            args.stationary or not 0 <= args.delay_ms <= 200
        ):
            parser.error("Read delay must be measured in [0, 200] ms for moving clips")
        if args.series and (not args.stationary or not args.plane):
            parser.error("Use --series with --stationary and --plane")
    with camera(args.camera) as read:
        if args.cmd == "record" and args.series:
            root = args.out
            tasks = [
                "still at measured marks",
                "roll left to right",
                "roll right to left",
                "diagonal to rest",
                "brief occlusion",
                "cluster and single",
            ]
            order = [i for i in range(6) for _ in range(2)] + list(range(6))
            for i, task in enumerate(order, 1):
                split = "test" if i > 12 else "dev"
                args.out = root / f"{i:02d}-{split}"
                input(
                    f"{i}/18  {tasks[task]}  Start reference video, then Enter to record. "
                )
                record(args, read)
            return
        (grid if args.cmd == "grid" else record)(args, read)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("Stopped. Any unfinished clip is marked incomplete.")
