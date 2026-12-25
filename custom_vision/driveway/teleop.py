"""Teleop video for the practice camera. No camera ownership or control outputs."""

import math
import queue
import threading
import time
import uuid
from pathlib import Path

from .session import Recorder
from .telemetry import Link

TOPIC = "/Kitbot/Practice/RecordingV1"


def active_run(packet, stamp, controls):
    # WPILib control word: attached + enabled only. No auto, E-stop, test or FMS.
    if controls != 33 or stamp is None or len(packet) != 8:
        return None
    if not all(math.isfinite(x) for x in packet):
        return None
    version, now, start, rb = packet[:4]
    if (
        version != 1
        or rb not in (0, 1)
        or start != int(start)
        or now != int(now)
        or not 0 < start <= min(stamp, now)
        or not -50_000 <= stamp - now <= 120_000
    ):
        return None
    return int(start)


class ClipWriter:
    """The camera thread never waits for open, compression, flush or close."""

    def __init__(self, root, device, plane):
        self.root, self.device, self.plane = Path(root), device, plane
        self.jobs = queue.Queue(8)
        self.status = "idle"
        self.failed = set()
        self.worker = threading.Thread(target=self._work, daemon=True)
        self.worker.start()

    def offer(self, run, item=None):
        try:
            self.jobs.put_nowait((run, item))
        except queue.Full:
            if run is not None:
                self.failed.add(run)
            self.status = "recording backlog"
            print(self.status, flush=True)

    def _work(self):
        current = rec = job = None

        def finish(complete):
            nonlocal rec
            if rec:
                obj, rec = rec, None
                obj.close(complete and current not in self.failed)
                self.status = (
                    f"saved {obj.count}"
                    if complete and current not in self.failed
                    else "incomplete"
                )
                print("Teleop", self.status, obj.path, flush=True)

        while True:
            try:
                try:
                    job = self.jobs.get(timeout=0.5)
                except queue.Empty:
                    finish(False)
                    current = None
                    continue
                if job is None:
                    finish(False)
                    return
                run, item = job
                if current != run or current in self.failed:
                    finish(item is None and run is None)
                    current = run
                if run is None or run in self.failed:
                    continue
                if rec is None:
                    name = (
                        time.strftime("%Y%m%d-%H%M%S")
                        + f"-{run}-{uuid.uuid4().hex[:8]}"
                    )
                    rec = Recorder(
                        self.root / name,
                        self.device,
                        self.plane,
                        source="Teleop webcam",
                        preview=False,
                        reserve_mib=2048,
                    )
                    print("Teleop recording", rec.path, flush=True)
                rec.add(*item)
                self.status = f"recording {rec.count}"
            except Exception as exc:  # A full disk must not terminate live vision.
                if current is not None:
                    self.failed.add(current)
                self.status = f"recording failed: {exc}"
                print(self.status, flush=True)
                if job is None:
                    return

    def close(self):
        try:
            self.jobs.put(None, timeout=1)
        except queue.Full:
            print("Teleop writer blocked at shutdown", flush=True)
            return
        self.worker.join(timeout=3)


class TeleopRecorder:
    def __init__(self, nt, root, device, plane):
        import ntcore

        self.link = Link(instance=nt)
        self.nt = nt
        self.gate = nt.getDoubleArrayTopic(TOPIC).subscribe(
            [], ntcore.PubSubOptions(periodic=0.01)
        )
        self.ds = nt.getIntegerTopic("/FMSInfo/FMSControlData").subscribe(-1)
        self.state = nt.getStringTopic("/SmartDashboard/Home/Decision").subscribe("")
        self.out = nt.getStringTopic("/Kitbot/Practice/Video").publish()
        self.writer = ClipWriter(root, device, plane)
        self.run = None
        self.last = None

    def sample(self, frame, us, dets, uncertain, dropped, boot, status, mono_packet):
        tel = self.link.read(us)
        packet, control = list(self.gate.get()), self.ds.get()
        stamp = tel["server_us"]
        run = active_run(packet, stamp, control) if self.nt.isConnected() else None
        if run is None:
            if self.run is not None:
                if not self.nt.isConnected() or (
                    control == 33 and (len(packet) < 3 or packet[2])
                ):
                    self.writer.failed.add(self.run)
                self.writer.offer(None)
            self.run = None
        else:
            self.run = run
            tel.update(
                camera_skips_total=dropped,
                camera_boot=boot,
                practice=status,
                decision_preview=self.state.get(),
                recording=packet,
                control_word=control,
                unconfirmed=uncertain,
                mono_packet=mono_packet,
            )
            tel["rows"] = [e for e in tel["rows"] if e["row"][1] >= run]
            if run not in self.writer.failed:
                self.writer.offer(run, (frame.copy(), us, dets, tel))
        if self.last != self.writer.status:
            self.last = self.writer.status
            self.out.set(self.last)

    def close(self):
        self.link.close()
        for sub in (self.gate, self.ds, self.state, self.out):
            sub.close()
        self.writer.close()
